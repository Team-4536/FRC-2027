"""Physics simulation of the swerve drive, run from `Robot.simulation_periodic`.

The robot code runs unchanged: it commands the SPARK MAXes and reads the encoders and NavX like on a real
robot. Each loop this module:
- Spins each drive wheel with the NEO's torque (from the SPARK's applied voltage, within its current limit)
  and steers each module with a DC motor model.
- Pushes the chassis (a rigid body with mass and rotational inertia) with each wheel's carpet friction, which
  grows with slip up to the coefficient of friction times the wheel's share of the weight. Wheels can slip,
  skid sideways, or stall.
- Keeps the chassis on the field with `telem/fieldGeometry.py`: walls and field elements stop motion into them,
  so the wheels stall or spin in place, as on a real robot. Overhead elements the robot fits under don't. The
  robot is its bumpers and, reaching out past them when deployed, its intake (`sim/robotShape.py`).
- Tilts the chassis on ramps: its height, pitch, and roll come from the floor under the wheels. Driving is
  otherwise unchanged (no gravity along the slope yet).
- Writes the results back into the simulated SPARK encoders and currents, the CANcoders, and the NavX
  (heading, pitch, roll, turn rate, and acceleration, including the spike when the robot hits a wall).

The robot's true pose comes from the chassis motion, not the wheels, so wheel slip shows up as odometry error.
It's published separately from the robot's own odometry so the two can be compared.

On blocks (odometry's `on_blocks`), the wheels are off the carpet: each spins on its motor's torque against its own
inertia and steers as usual, while the chassis stays where it is and touches nothing.

With `SIMBOT_PHYSICS=mujoco` in the environment (and SimBot's `simbot-physics` package installed), the chassis is a
rigid body in a MuJoCo model of the field instead: walls, elements and ramps are 3D collisions, and the robot tilts
and climbs with gravity. The wheels are the same model, solved in the same 0.5 ms slices from the chassis's velocity
at the start of each 5 ms MuJoCo step; MuJoCo applies the momentum they add as a force and torque over the step.
"""

import json
import os
from math import cos, hypot, sin
from pathlib import Path

from ntcore import NetworkTableInstance
from rev import SparkMaxSim
from wpilib import Field2d
from wpilib.simulation import DCMotorSim, RoboRioSim, SimDeviceSim
from wpimath import (
    DCMotor,
    Models,
    Pose2d,
    Pose3d,
    Quaternion,
    Rotation2d,
    Rotation3d,
    Translation2d,
    Translation3d,
)

from sim import robotShape
from subsystems.swerveDrive import SwerveDrive, SwerveModule
from telem.fieldGeometry import DEFAULT_FIELD, FieldGeometry, RobotPart
from telem.networkTablesMixin import NetworkTablesMixin
from utils.constants import (
    BUMPER_LENGTH,
    BUMPER_WIDTH,
    MODULE_DISTANCE,
    NEAR_ZERO,
    TAU,
)
from utils.units import (
    kilogram_square_meters,
    kilograms,
    meters,
    meters_per_second,
    radians,
    radians_per_second,
    revolutions_per_minute,
    seconds,
)

# TODO: Placeholder physical constants until the 2027 robot exists
ROBOT_MASS: kilograms = 55.0  # robot + battery + bumpers
FRAME_SIZE: meters = 2 * MODULE_DISTANCE + 0.14  # square frame around the modules
# Treating the robot as a uniform square plate
ROBOT_MOI: kilogram_square_meters = ROBOT_MASS * (2 * FRAME_SIZE**2) / 12
AZIMUTH_MOI: kilogram_square_meters = 0.004  # one module's steering assembly
WHEEL_MOI: kilogram_square_meters = (
    0.005  # wheel, gears, and motor rotor, as felt at the wheel
)
WHEEL_FRICTION = 1.1  # treaded wheels on carpet
# Slip speed at which a wheel reaches full friction. Below the friction limit a stalled wheel creeps at about
# this speed times (force / limit), so it should be small; the chassis steps need it to be at least ~0.01 m/s.
FULL_GRIP_SLIP: meters_per_second = 0.02
GRAVITY = 9.81

# The physics runs in 0.5 ms slices. The stiffest part (a wheel gripping the carpet) is solved implicitly; the
# chassis gripping the carpet settles in about 1 ms.
SUBSTEP: seconds = 0.0005
# How often walls are checked. While touching a wall, motion into it is also blocked on every physics step,
# found by checking with bumpers this much bigger.
COLLISION_STEP: seconds = 0.005
CONTACT_MARGIN: meters = 0.002
# How often the simulated SPARK controllers run (SparkSim.iterate). Real SPARKs run their closed loop at about
# 1 kHz, but every iterate() changes several sim device values and HALSim sends a WebSocket message for each
# change: at 1 ms that was ~72,000 messages/s, which overflowed the HALSim server (a stack overflow in
# wpinet's WebSocket writer) as soon as SimBot connected.
CONTROLLER_STEP: seconds = 0.02

NAVX_SIM_DEVICE = "NavX3[{}]"
NEO = DCMotor.neo(1)


def _rad_per_sec_to_rpm(velocity: radians_per_second) -> revolutions_per_minute:
    return velocity / TAU * 60.0


class _Azimuth:
    """A steering motor: the SPARK's applied output powers a DC motor model, and the model's velocity is fed
    back into the SPARK so its closed loop and encoder see it."""

    def __init__(self, spark_sim: SparkMaxSim) -> None:
        self._spark_sim = spark_sim
        self._mechanism = DCMotorSim(
            Models.single_jointed_arm_from_physical_constants(
                NEO, AZIMUTH_MOI, SwerveModule.AZIMUTH_GEARING
            ),
            NEO,
        )
        # Follow the Driver Station enable like a real SPARK, so outputs drop to zero while disabled
        self._spark_sim.use_driver_station_enable()
        self.voltage = 0.0

    def step(self, dt: seconds) -> None:
        self._mechanism.set_input_voltage(self.voltage)
        self._mechanism.update(dt)

    def run_controller(self, dt: seconds, vbus: float) -> None:
        rpm = _rad_per_sec_to_rpm(
            self._mechanism.get_angular_velocity() * SwerveModule.AZIMUTH_GEARING
        )
        self._spark_sim.iterate(rpm, vbus, dt)
        # iterate() leaves the current as NaN, so report the model's
        self._spark_sim.set_motor_current(abs(self._mechanism.get_current_draw()))
        self.voltage = self._spark_sim.get_applied_output() * vbus

    @property
    def rotations(self) -> float:
        return self._mechanism.get_angular_position_rotations()

    @property
    def velocity(self) -> radians_per_second:
        return self._mechanism.get_angular_velocity()


class _Module:
    """One swerve module's simulated hardware: a drive wheel that grips the carpet, and its steering."""

    def __init__(self, module: SwerveModule) -> None:
        self._module = module
        location = module.get_location()
        self.x, self.y = location.x, location.y  # robot coordinates
        self.azimuth = _Azimuth(
            SparkMaxSim(module.get_azimuth_motor().get_controller(), NEO)
        )
        self._drive_spark = SparkMaxSim(module.get_drive_motor().get_controller(), NEO)
        self._drive_spark.use_driver_station_enable()
        self.drive_voltage = 0.0
        self.wheel_speed: radians_per_second = 0.0
        self.current = 0.0
        # How hard the floor pushes up on this wheel (N): its share of the weight, or with 3D physics what MuJoCo
        # reports (none in the air, more on the rear wheels while accelerating)
        self.load = ROBOT_MASS * GRAVITY / 4

    def drive_torque(self) -> float:
        """Torque at the wheel from the drive motor, within the SPARK's current limit."""
        motor_speed = self.wheel_speed * SwerveModule.DRIVE_GEARING
        current = (self.drive_voltage - motor_speed / NEO.kv) / NEO.r
        limit = SwerveModule.DRIVE_CURRENT_LIMIT
        self.current = max(-limit, min(limit, current))
        return self.current * NEO.kt * SwerveModule.DRIVE_GEARING

    def run_controllers(self, dt: seconds, vbus: float) -> None:
        rpm = _rad_per_sec_to_rpm(self.wheel_speed * SwerveModule.DRIVE_GEARING)
        self._drive_spark.iterate(rpm, vbus, dt)
        self._drive_spark.set_motor_current(abs(self.current))
        self.drive_voltage = self._drive_spark.get_applied_output() * vbus
        self.azimuth.run_controller(dt, vbus)

    def write_absolute_encoder(self) -> None:
        sim_state = self._module.get_absolute_encoder().sim_state
        sim_state.set_raw_position(self.azimuth.rotations)
        sim_state.set_velocity(self.azimuth.velocity / TAU)


class SwerveDriveSim(NetworkTablesMixin):
    """Simulates the swerve drive's physics and owns the robot's true pose in simulation.
    - Publishes the true pose under `sim/` (`Field` and `true_pose`), next to the robot's own odometry field,
      `robot_pose3d` (the true pose with height and tilt), `contacts`: the names of the field elements the robot
      is touching, and `surfaces`: the names of the ramps under its wheels.
    - Publishes once, for viewers like SimBot: `field_geometry` (the field file, as JSON) and `robot_footprint`
      (the bumper outline's corners in robot coordinates). `robot_colliders` (JSON: `{"version": 1, "parts":
      [...]}`, each part a field file obstacle in robot coordinates) is the shape it collides with, published again
      when the intake moves.
    - `intake_angle` (radians, Model Primer's "Intake": 0 deployed, the default, -π/2 stowed) is the intake's angle
      for collisions. Until there's an intake subsystem to call `set_intake_angle`, a viewer (SimBot) can set it.
    - Call `update` once per robot loop from `simulation_periodic`, with `on_blocks` from odometry.
    """

    def __init__(
        self,
        swerve_drive: SwerveDrive,
        gyro_can_id: int,
        init_pose: Pose2d,
        field_file: Path = DEFAULT_FIELD,
    ) -> None:
        super().__init__(table_str="sim")

        self._modules = [_Module(m) for m in swerve_drive.get_modules()]
        self._navx = SimDeviceSim(NAVX_SIM_DEVICE.format(gyro_can_id))
        self._geometry = FieldGeometry.load(field_file)
        self._field = Field2d()
        # Chassis state, in field coordinates
        self._x, self._y, self._heading = (
            init_pose.x,
            init_pose.y,
            init_pose.rotation().radians(),
        )
        self._vx = self._vy = self._omega = 0.0
        # A real NavX reads 0 at power-on whichever way the robot faces, so the gyro reports heading since boot
        self._boot_heading = self._heading
        self._contacts: list[str] = []
        self._pose3d = Pose3d()
        self._surfaces: list[str] = []
        self._wall_normal: tuple[float, float] | None = None
        self._acceleration = (0.0, 0.0)  # robot coordinates, m/s²
        # Next to what this logs: telemetry tables are published under /Telemetry in NetworkTables
        table = NetworkTableInstance.get_default().get_table(
            "/Telemetry/" + self._table.get_path().strip("/")
        )
        self._intake_entry = table.get_double_topic("intake_angle").get_entry(
            robotShape.INTAKE_DEPLOYED
        )
        self._intake_entry.set(robotShape.INTAKE_DEPLOYED)
        # A viewer's request to put the game pieces back where they start (SimBot's Reset Game Pieces): a counter, and
        # each changed value resets once, so a client resending its last value on reconnecting doesn't
        self._reset_pieces = table.get_integer_topic("pieces/reset").subscribe(0)
        self._last_reset = self._reset_pieces.get()
        self._parts = robotShape.robot_parts(robotShape.INTAKE_DEPLOYED)
        self._published_parts: list[RobotPart] = []
        # 3D physics (SimBot's simbot-physics, on MuJoCo), when asked for: the chassis is a rigid body there
        self._world = self._make_world(field_file) if os.environ.get("SIMBOT_PHYSICS") == "mujoco" else None
        self._world_parts = list(self._parts)

        self.log("field_geometry", field_file.read_text(), type_string="json")
        half_length, half_width = BUMPER_LENGTH / 2.0, BUMPER_WIDTH / 2.0
        self.log(
            "robot_footprint",
            [
                Translation2d(half_length, half_width),
                Translation2d(-half_length, half_width),
                Translation2d(-half_length, -half_width),
                Translation2d(half_length, -half_width),
            ],
            element_type=Translation2d,
        )
        self._publish_colliders()
        self._collide()
        self._update_terrain()
        if self._world is not None:
            # Out of anything the start overlapped, as the flat physics put it
            self._world.teleport(self._x, self._y, self._heading)
            self._read_world()
        self._write_sensors()

    def _make_world(self, field_file: Path):
        from simbot_physics import Game, Part, Robot, World

        robot = Robot(
            mass=ROBOT_MASS,
            moi=ROBOT_MOI,
            wheels=[(m.x, m.y) for m in self._modules],
            wheel_radius=SwerveModule.WHEEL_DIAMETER / 2.0,
            parts=[
                Part(p.name, p.center, p.size, p.bottom, min(p.top, 3.0))
                for p in self._parts
            ],
        )
        # The game's pieces on the field (SIMBOT_GAME names another bundled game, or a game file)
        game = Game.load(os.environ.get("SIMBOT_GAME", "2026-rebuilt"))
        print(f"SwerveDriveSim: 3D physics (MuJoCo), {game.year} {game.name}")
        world = World(
            json.loads(field_file.read_text()),
            robot,
            start=(self._x, self._y, self._heading),
            game=game,
        )
        # For viewers: what each kind of piece is, and what's held off the field
        self.log(
            "game_pieces",
            json.dumps(
                {
                    "version": 1,
                    "game": f"{game.year} {game.name}",
                    "pieces": {
                        kind.name: {"shape": "sphere", "diameter": kind.diameter}
                        for kind in game.pieces.values()
                    },
                    "reserves": game.reserve_counts,
                    # Where pieces score (the field file's goals): their counts are `goals/counts`, in this order
                    "goals": [{"name": g.name, "alliance": g.alliance} for g in world.goals],
                }
            ),
            type_string="json",
        )
        return world

    def set_intake_angle(self, angle: radians) -> None:
        """The intake's angle (0 deployed, -π/2 stowed), for an intake subsystem's sim to call each loop."""
        self._intake_entry.set(angle)

    def update(self, dt: seconds, on_blocks: bool = False) -> None:
        self._parts = robotShape.robot_parts(self._intake_entry.get())
        self._publish_colliders()
        vbus = RoboRioSim.get_vin_voltage()
        if on_blocks:
            # Lifted: whatever it was doing, the chassis stops where it is
            self._vx = self._vy = self._omega = 0.0
            self._wall_normal = None
        start_velocity = (self._vx, self._vy)
        if self._world is not None:
            reset = self._reset_pieces.get()
            if reset != self._last_reset:
                self._last_reset = reset
                self._world.reset_pieces()
            self._update_world(dt, on_blocks)
        else:
            self._update_flat(dt, on_blocks)

        # Acceleration over the loop, in robot coordinates (what the NavX feels, including wall impacts)
        ax = (self._vx - start_velocity[0]) / dt
        ay = (self._vy - start_velocity[1]) / dt
        c, s = cos(self._heading), sin(self._heading)
        self._acceleration = (ax * c + ay * s, -ax * s + ay * c)

        for module in self._modules:
            module.run_controllers(dt, vbus)
        # TODO: Feed motor currents into BatterySim to model voltage sag
        self._write_sensors()
        self._publish()

    def _update_flat(self, dt: seconds, on_blocks: bool) -> None:
        """The 2.5D physics: the chassis integrated here, collisions resolved against the field file."""
        steps = max(1, round(dt / SUBSTEP))
        step_dt = dt / steps
        steps_per_collision = max(1, round(COLLISION_STEP / step_dt))
        contacts: set[str] = set()
        for step in range(1, steps + 1):
            if on_blocks:
                self._step_wheels_in_air(step_dt)
                continue
            self._step_physics(step_dt)
            if step % steps_per_collision == 0 or step == steps:
                contacts.update(self._collide())
        self._contacts = sorted(contacts)
        self._update_terrain()

    def _update_world(self, dt: seconds, on_blocks: bool) -> None:
        """The 3D physics: each MuJoCo step, the wheels push the chassis from where MuJoCo has it going."""
        world = self._world
        # Walls are MuJoCo's here: the flat physics' wall blocking would clip the chassis's velocity in every slice
        # (one wall touched at startup ratcheted the robot sideways)
        self._wall_normal = None
        self._move_world_parts()
        slices = max(1, round(world.timestep / SUBSTEP))
        for _ in range(max(1, round(dt / world.timestep))):
            if on_blocks:
                # Lifted: the chassis stays where it is and the wheels spin free
                for _ in range(slices):
                    self._step_wheels_in_air(world.timestep / slices)
                continue
            self._vx, self._vy, self._omega = world.velocity
            self._heading = world.heading
            # Each wheel grips as hard as it's pressed into the floor
            for module, load in zip(self._modules, world.wheel_loads()):
                module.load = load
            before = (self._vx, self._vy, self._omega)
            for _ in range(slices):
                self._step_physics(world.timestep / slices)
            # The momentum the wheels added over the step, applied by MuJoCo with the walls and ramps pushing back
            world.step(
                force=(
                    ROBOT_MASS * (self._vx - before[0]) / world.timestep,
                    ROBOT_MASS * (self._vy - before[1]) / world.timestep,
                ),
                torque=ROBOT_MOI * (self._omega - before[2]) / world.timestep,
            )
        if on_blocks:
            self._vx = self._vy = self._omega = 0.0
        else:
            self._vx, self._vy, self._omega = world.velocity
        self._read_world()

    def _move_world_parts(self) -> None:
        """Parts that moved (the intake swinging) move in the world too."""
        for part, before in zip(self._parts, self._world_parts):
            if part != before:
                self._world.move_part(part.name, part.center, part.bottom)
        self._world_parts = list(self._parts)

    def _read_world(self) -> None:
        """The chassis's pose and contacts as MuJoCo has them."""
        (x, y, z), (w, qx, qy, qz) = self._world.pose
        self._x, self._y, self._heading = x, y, self._world.heading
        self._pose3d = Pose3d(Translation3d(x, y, z), Rotation3d(Quaternion(w, qx, qy, qz)))
        self._contacts = self._world.contacts()
        c, s = cos(self._heading), sin(self._heading)
        self._surfaces = self._geometry.surfaces_under(
            [(x + u * c - v * s, y + u * s + v * c) for u, v in ((m.x, m.y) for m in self._modules)]
        )

    def _step_physics(self, dt: seconds) -> None:
        radius = SwerveModule.WHEEL_DIAMETER / 2.0
        c, s = cos(self._heading), sin(self._heading)
        force_x = force_y = torque = 0.0
        for module in self._modules:
            module.azimuth.step(dt)
            # Where the module is relative to the robot's center, and how fast that point moves, on the field
            rx, ry = module.x * c - module.y * s, module.x * s + module.y * c
            ground_vx = self._vx - self._omega * ry
            ground_vy = self._vy + self._omega * rx
            wheel_angle = self._heading + module.azimuth.rotations * TAU
            ux, uy = cos(wheel_angle), sin(wheel_angle)
            along = ground_vx * ux + ground_vy * uy
            across = -ground_vx * uy + ground_vy * ux
            # Slip: how fast the tread moves over the carpet, along the wheel and across it. While gripping,
            # friction is stiff (proportional to slip), so the wheel speed is solved implicitly to stay stable;
            # once sliding, friction is capped and the explicit update is fine.
            max_friction = WHEEL_FRICTION * module.load
            stiffness = max_friction / FULL_GRIP_SLIP
            torque_in = module.drive_torque()
            gripping_speed = (
                WHEEL_MOI / dt * module.wheel_speed
                + torque_in
                + radius * stiffness * along
            ) / (WHEEL_MOI / dt + stiffness * radius**2)
            slip_along = gripping_speed * radius - along
            slip_across = -across
            if hypot(slip_along, slip_across) <= FULL_GRIP_SLIP:
                module.wheel_speed = gripping_speed
                f_along, f_across = stiffness * slip_along, stiffness * slip_across
            else:
                slip_along = module.wheel_speed * radius - along
                slip = max(hypot(slip_along, slip_across), NEAR_ZERO)
                f_along = max_friction * slip_along / slip
                f_across = max_friction * slip_across / slip
                # The carpet pushes back on the wheel as hard as the wheel pushes the robot
                module.wheel_speed += (torque_in - f_along * radius) / WHEEL_MOI * dt
            fx = f_along * ux - f_across * uy
            fy = f_along * uy + f_across * ux
            force_x += fx
            force_y += fy
            torque += rx * fy - ry * fx

        self._vx += force_x / ROBOT_MASS * dt
        self._vy += force_y / ROBOT_MASS * dt
        self._omega += torque / ROBOT_MOI * dt
        self._block_motion_into_wall()
        self._x += self._vx * dt
        self._y += self._vy * dt
        self._heading += self._omega * dt

    def _step_wheels_in_air(self, dt: seconds) -> None:
        """On blocks: the wheels spin and steer with nothing pushing back but their own inertia."""
        for module in self._modules:
            module.azimuth.step(dt)
            module.wheel_speed += module.drive_torque() / WHEEL_MOI * dt

    def _collide(self) -> list[str]:
        """Push the chassis out of walls and obstacles, stop its motion into them, and note which way any wall
        it's touching faces."""
        before = Pose2d(self._x, self._y, Rotation2d(self._heading))
        after, contacts = self._geometry.resolve_parts(before, self._parts)
        self._x, self._y = after.x, after.y
        self._wall_normal = self._push_direction(before, after)
        self._block_motion_into_wall()

        # A robot resting against a wall isn't overlapping it, so look for walls just beyond the bumpers. That
        # decides both what it's touching and which motion to block until the next check. Any overlap counts: a
        # robot blocked within the margin (it can rest up to the margin away) is touching.
        margin = 2 * CONTACT_MARGIN
        probe, touching = self._geometry.resolve_parts(
            after,
            [part.grown(margin) for part in self._parts],
            contact_tolerance=0.0,
        )
        self._wall_normal = self._push_direction(after, probe)
        return sorted(set(contacts) | set(touching))

    def _update_terrain(self) -> None:
        """Stand the chassis on the floor under its wheels."""
        wheels = [(m.x, m.y) for m in self._modules]
        self._pose3d = self._geometry.terrain(self.get_pose(), wheels)
        c, s = cos(self._heading), sin(self._heading)
        self._surfaces = self._geometry.surfaces_under(
            [(self._x + u * c - v * s, self._y + u * s + v * c) for u, v in wheels]
        )

    @staticmethod
    def _push_direction(before: Pose2d, after: Pose2d) -> tuple[float, float] | None:
        push_x, push_y = after.x - before.x, after.y - before.y
        push = hypot(push_x, push_y)
        return (push_x / push, push_y / push) if push > 0.0 else None

    def _block_motion_into_wall(self) -> None:
        """Walls don't bounce: lose the velocity into a wall the robot is touching."""
        if self._wall_normal is None:
            return
        nx, ny = self._wall_normal
        into = self._vx * nx + self._vy * ny
        if into < 0.0:
            self._vx -= into * nx
            self._vy -= into * ny

    def _publish_colliders(self) -> None:
        if self._parts == self._published_parts:
            return
        self._published_parts = self._parts
        colliders = {"version": 1, "parts": [part.to_json() for part in self._parts]}
        self.log("robot_colliders", json.dumps(colliders), type_string="json")

    def get_pose(self) -> Pose2d:
        return Pose2d(self._x, self._y, Rotation2d(self._heading))

    def get_robot_parts(self) -> list[RobotPart]:
        return self._parts

    def get_pose3d(self) -> Pose3d:
        return self._pose3d

    def get_field_geometry(self) -> FieldGeometry:
        return self._geometry

    def get_contacts(self) -> list[str]:
        return self._contacts

    def reset_pose(self, pose: Pose2d) -> None:
        """Teleport the simulated robot and stop it (the gyro and encoders keep counting, like picking up a real
        robot)."""
        self._x, self._y = pose.x, pose.y
        self._heading = pose.rotation().radians()
        self._vx = self._vy = self._omega = 0.0
        if self._world is not None:
            self._world.teleport(self._x, self._y, self._heading)
            self._read_world()
        else:
            self._contacts = self._collide()
            self._update_terrain()
        self._write_sensors()

    def _write_sensors(self) -> None:
        for module in self._modules:
            module.write_absolute_encoder()

        # NavX3 headings are counterclockwise-positive, matching WPILib. `Yaw` wraps to ±180; `Angle` is continuous.
        # The NavX applies resetYaw() itself, so the sim always writes the heading since boot. Its rate and
        # acceleration values are read back unchanged in radians/s and m/s². Pitch and roll (degrees) follow
        # WPILib's Rotation3d (nose up is negative pitch, left side up is positive roll), and `Quaternion6`, which
        # getRotation3d() reads, is the same orientation. TODO: Check the signs against a real NavX3
        heading_since_boot = self._heading - self._boot_heading
        tilt = self._pose3d.rotation()
        self._navx.get_double("Yaw").set(Rotation2d(heading_since_boot).degrees())
        self._navx.get_double("Angle").set(heading_since_boot / TAU * 360.0)
        self._navx.get_double("Pitch").set(tilt.y_degrees)
        self._navx.get_double("Roll").set(tilt.x_degrees)
        quaternion = Rotation3d(tilt.x, tilt.y, heading_since_boot).get_quaternion()
        self._navx.get_double("Quaternion6 W").set(quaternion.w)
        self._navx.get_double("Quaternion6 X").set(quaternion.x)
        self._navx.get_double("Quaternion6 Y").set(quaternion.y)
        self._navx.get_double("Quaternion6 Z").set(quaternion.z)
        self._navx.get_double("Angular Velocity Z").set(self._omega)
        self._navx.get_double("Acceleration X").set(self._acceleration[0])
        self._navx.get_double("Acceleration Y").set(self._acceleration[1])

    def _publish_pieces(self) -> None:
        """Where each game piece is (`pieces/<kind>`, field meters, the middle of each), and how many each goal has
        scored (`goals/counts`, in `game_pieces`' goals order)."""
        for kind in self._world.game.pieces if self._world.game else ():
            self.log(
                f"pieces/{kind}",
                [Translation3d(x, y, z) for x, y, z in self._world.piece_positions(kind)],
                element_type=Translation3d,
            )
        if self._world.goals:
            self.log("goals/counts", [goal.count for goal in self._world.goals], element_type=int)

    def _publish(self) -> None:
        if self._world is not None:
            self._publish_pieces()
        pose = self.get_pose()
        self._field.set_robot_pose(pose)
        self.log("Field", self._field)
        self.log("true_pose", pose)
        self.log("robot_pose3d", self._pose3d)
        self.log("contacts", self._contacts, element_type=str)
        self.log("surfaces", self._surfaces, element_type=str)
        self.log(
            "drive_currents", [m.current for m in self._modules], element_type=float
        )
