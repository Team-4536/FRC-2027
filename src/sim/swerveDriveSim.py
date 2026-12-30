"""The simulated swerve drive: its motors, steering, and wheels gripping the carpet.

The robot code runs unchanged: it commands the SPARK MAXes and reads their encoders and the CANcoders like on a real
robot. This module:
- Spins each drive wheel with the NEO's torque (from the SPARK's applied voltage, within its current limit)
  and steers each module with a DC motor model.
- Works out each wheel's carpet friction, which grows with slip up to the coefficient of friction times the wheel's
  load. Wheels can slip, skid sideways, or stall.
- Writes the results back into the simulated SPARK encoders and the CANcoders.

How the chassis moves under those forces is the chassis physics' part (`sim/chassisPhysics.py`).
"""

from math import cos, hypot, sin

from rev import SparkMaxSim
from wpilib.simulation import DCMotorSim
from wpimath import DCMotor, Models

from subsystems.swerveDrive import SwerveDrive, SwerveModule
from utils.constants import NEAR_ZERO, TAU
from utils.units import (
    kilogram_square_meters,
    meters_per_second,
    radians,
    radians_per_second,
    revolutions_per_minute,
    seconds,
)

# TODO: Placeholder physical constants until the 2027 robot exists
AZIMUTH_MOI: kilogram_square_meters = 0.004  # one module's steering assembly
WHEEL_MOI: kilogram_square_meters = (
    0.005  # wheel, gears, and motor rotor, as felt at the wheel
)
WHEEL_FRICTION = 1.1  # treaded wheels on carpet
# Slip speed at which a wheel reaches full friction. Below the friction limit a stalled wheel creeps at about
# this speed times (force / limit), so it should be small; the chassis steps need it to be at least ~0.01 m/s.
FULL_GRIP_SLIP: meters_per_second = 0.02

# The physics runs in 0.5 ms slices. The stiffest part (a wheel gripping the carpet) is solved implicitly; the
# chassis gripping the carpet settles in about 1 ms.
SUBSTEP: seconds = 0.0005

NEO = DCMotor.neo(1)


def _rad_per_sec_to_rpm(velocity: radians_per_second) -> revolutions_per_minute:
    return velocity / TAU * 60.0


class _Azimuth:
    """A steering motor: the SPARK's applied output powers a DC motor model, and the model's velocity is fed
    back into the SPARK so its closed loop and encoder see it."""

    def __init__(self, spark_sim: SparkMaxSim) -> None:
        self._spark_sim = spark_sim
        self._mechanism = DCMotorSim(
            Models.angular_position_from_physical_constants(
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
        # TODO: REVLib 2027.0.0b1 dropped set_motor_current (it models current itself, set_plant/set_load), so the
        # model's current draw isn't reported to the SPARK any more
        self.voltage = self._spark_sim.get_applied_output() * vbus

    @property
    def rotations(self) -> float:
        return self._mechanism.get_angular_position_rotations()

    @property
    def velocity(self) -> radians_per_second:
        return self._mechanism.get_angular_velocity()


class _Module:
    """One swerve module's simulated hardware: a drive wheel that grips the carpet, and its steering."""

    def __init__(self, module: SwerveModule, load: float) -> None:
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
        self.load = load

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
        self.drive_voltage = self._drive_spark.get_applied_output() * vbus
        self.azimuth.run_controller(dt, vbus)

    def write_absolute_encoder(self) -> None:
        sim_state = self._module.get_absolute_encoder().sim_state
        sim_state.set_raw_position(self.azimuth.rotations)
        sim_state.set_velocity(self.azimuth.velocity / TAU)


class SwerveDriveSim:
    """The four modules' simulated hardware. The chassis physics calls `step` (or `step_in_air`) every slice; the robot
    sim calls `run_controllers` and `write_sensors` once per robot loop.

    The SPARK controllers run once per loop, not at a real SPARK's ~1 kHz: every iterate() changes several sim device
    values and HALSim sends a WebSocket message for each change. At 1 ms that was ~72,000 messages/s, which
    overflowed the HALSim server (a stack overflow in wpinet's WebSocket writer) as soon as SimBot connected.
    """

    def __init__(self, swerve_drive: SwerveDrive, robot_weight: float) -> None:
        """`robot_weight` (N) is shared equally by the wheels until `set_loads` says otherwise."""
        self._modules = [_Module(m, robot_weight / 4) for m in swerve_drive.get_modules()]

    @property
    def wheel_locations(self) -> list[tuple[float, float]]:
        """Where each wheel is, in robot coordinates."""
        return [(m.x, m.y) for m in self._modules]

    @property
    def currents(self) -> list[float]:
        return [m.current for m in self._modules]

    def set_loads(self, loads: list[float]) -> None:
        """How hard each wheel is pressed into the floor (N)."""
        for module, load in zip(self._modules, loads):
            module.load = load

    def step(
        self,
        dt: seconds,
        heading: radians,
        vx: meters_per_second,
        vy: meters_per_second,
        omega: radians_per_second,
    ) -> tuple[float, float, float]:
        """Run the wheels for a slice on a chassis moving like this on the field.

        :return: What they push the chassis with, in field coordinates: force x and y (N), and torque (N·m).
        """
        radius = SwerveModule.WHEEL_DIAMETER / 2.0
        c, s = cos(heading), sin(heading)
        force_x = force_y = torque = 0.0
        for module in self._modules:
            module.azimuth.step(dt)
            # Where the module is relative to the robot's center, and how fast that point moves, on the field
            rx, ry = module.x * c - module.y * s, module.x * s + module.y * c
            ground_vx = vx - omega * ry
            ground_vy = vy + omega * rx
            wheel_angle = heading + module.azimuth.rotations * TAU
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
        return force_x, force_y, torque

    def step_in_air(self, dt: seconds) -> None:
        """On blocks: the wheels spin and steer with nothing pushing back but their own inertia."""
        for module in self._modules:
            module.azimuth.step(dt)
            module.wheel_speed += module.drive_torque() / WHEEL_MOI * dt

    def run_controllers(self, dt: seconds, vbus: float) -> None:
        for module in self._modules:
            module.run_controllers(dt, vbus)

    def write_sensors(self) -> None:
        for module in self._modules:
            module.write_absolute_encoder()
