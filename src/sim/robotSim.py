"""The simulated robot, run from `Robot.simulation_periodic`: it owns the robot's true pose and ties the parts together.

- `sim/swerveDriveSim.py`: the motors, steering, and wheels gripping the carpet.
- The chassis they push (`sim/chassisPhysics.py`), moved by one of two physics: `sim/flatPhysics.py`, or
  `sim/mujocoPhysics.py` with `SIMBOT_PHYSICS=mujoco` in the environment (and SimBot's `simbot-physics` installed).
- `sim/robotShape.py`: the shape that collides, the bumpers and, reaching out past them when deployed, the intake.

The robot code runs unchanged. This writes the onboard IMU (heading, pitch, roll, turn rate, and acceleration, including
the spike when the robot hits a wall), and the drive sim writes the motors' encoders and the CANcoders.

The robot's true pose comes from the chassis motion, not the wheels, so wheel slip shows up as odometry error.
It's published separately from the robot's own odometry so the two can be compared.

On blocks (odometry's `on_blocks`), the wheels are off the carpet: each spins on its motor's torque against its own
inertia and steers as usual, while the chassis stays where it is and touches nothing.
"""

import json
import os
from math import cos, sin
from pathlib import Path

from ntcore import NetworkTableInstance
from wpilib import Field2d
from wpilib.simulation import OnboardIMUSim, SystemcoreSim
from wpimath import Pose2d, Pose3d, Translation2d

from sim import robotShape
from sim.chassisPhysics import GRAVITY, ROBOT_MASS, ChassisPhysics
from sim.flatPhysics import FlatPhysics
from sim.swerveDriveSim import SwerveDriveSim
from subsystems.swerveDrive import SwerveDrive
from telem.fieldGeometry import DEFAULT_FIELD, FieldGeometry, RobotPart, read_field_file
from telem.networkTablesMixin import NetworkTablesMixin
from utils.constants import BUMPER_LENGTH, BUMPER_WIDTH
from utils.units import radians, seconds


class RobotSim(NetworkTablesMixin):
    """Simulates the robot on the field and owns the robot's true pose in simulation.
    - Publishes the true pose under `sim/` (`Field` and `true_pose`), next to the robot's own odometry field,
      `robot_pose3d` (the true pose with height and tilt), `contacts`: the names of the field elements the robot
      is touching, and `surfaces`: the names of the ramps under its wheels.
    - Publishes once, for viewers like SimBot: `field_geometry` (the field file, as JSON, in the robot code's field
      frame: its `frame` is `utils.fieldFrame.FieldFrame`'s value) and `robot_footprint`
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
        init_pose: Pose2d,
        field_file: Path = DEFAULT_FIELD,
    ) -> None:
        super().__init__(table_str="sim")

        self._drive = SwerveDriveSim(swerve_drive, robot_weight=ROBOT_MASS * GRAVITY)
        self._imu = OnboardIMUSim()
        self._geometry = FieldGeometry.load(field_file)
        self._field = Field2d()
        # A real gyro reads 0 at power-on whichever way the robot faces, so the gyro reports heading since boot
        self._boot_heading = init_pose.rotation().radians()
        self._acceleration = (0.0, 0.0)  # robot coordinates, m/s²
        # Next to what this logs: telemetry tables are published under /Telemetry in NetworkTables
        table = NetworkTableInstance.get_default().get_table(
            "/Telemetry/" + self._table.get_path().strip("/")
        )
        self._intake_entry = table.get_double_topic("intake_angle").get_entry(
            robotShape.INTAKE_DEPLOYED
        )
        self._intake_entry.set(robotShape.INTAKE_DEPLOYED)
        self._parts = robotShape.robot_parts(robotShape.INTAKE_DEPLOYED)
        self._published_parts: list[RobotPart] = []
        self._physics = self._make_physics(init_pose, field_file)

        # In the robot code's field frame, saying which (`frame`)
        self.log("field_geometry", json.dumps(read_field_file(field_file), indent=2), type_string="json")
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
        self._write_sensors()

    def _make_physics(self, start: Pose2d, field_file: Path) -> ChassisPhysics:
        if os.environ.get("SIMBOT_PHYSICS") == "mujoco":
            # Imported only when asked for: it needs SimBot's simbot-physics package
            from sim.mujocoPhysics import MujocoPhysics

            return MujocoPhysics(self._drive, self._geometry, start, self._parts, field_file)
        return FlatPhysics(self._drive, self._geometry, start, self._parts)

    def set_intake_angle(self, angle: radians) -> None:
        """The intake's angle (0 deployed, -π/2 stowed), for an intake subsystem's sim to call each loop."""
        self._intake_entry.set(angle)

    def update(self, dt: seconds, on_blocks: bool = False) -> None:
        self._parts = robotShape.robot_parts(self._intake_entry.get())
        self._publish_colliders()
        vbus = SystemcoreSim.get_vin_voltage()
        physics = self._physics
        if on_blocks:
            # Lifted: whatever it was doing, the chassis stops where it is
            physics.stop()
        start_velocity = (physics.vx, physics.vy)
        physics.update(dt, self._parts, on_blocks)

        # Acceleration over the loop, in robot coordinates (what the IMU feels, including wall impacts)
        ax = (physics.vx - start_velocity[0]) / dt
        ay = (physics.vy - start_velocity[1]) / dt
        c, s = cos(physics.heading), sin(physics.heading)
        self._acceleration = (ax * c + ay * s, -ax * s + ay * c)

        self._drive.run_controllers(dt, vbus)
        # TODO: Feed motor currents into BatterySim to model voltage sag
        self._write_sensors()
        self._publish()

    def get_pose(self) -> Pose2d:
        return self._physics.pose

    def get_robot_parts(self) -> list[RobotPart]:
        return self._parts

    def get_pose3d(self) -> Pose3d:
        return self._physics.pose3d

    def get_field_geometry(self) -> FieldGeometry:
        return self._geometry

    def get_contacts(self) -> list[str]:
        return self._physics.contacts

    def reset_pose(self, pose: Pose2d) -> None:
        """Teleport the simulated robot and stop it (the gyro and encoders keep counting, like picking up a real
        robot)."""
        self._physics.teleport(pose)
        self._write_sensors()

    def _write_sensors(self) -> None:
        self._drive.write_sensors()

        # The gyro is Systemcore's onboard IMU (`telem/gyroscope.py`), counterclockwise-positive in radians like
        # WPILib. It applies reset_yaw() itself (as a trim), so the sim always writes the heading since boot. Pitch and
        # roll follow WPILib's Rotation3d (nose up is negative pitch, left side up is positive roll).
        # TODO: Check the axes against a real Systemcore for the mount orientation the robot uses
        heading_since_boot = self._physics.heading - self._boot_heading
        tilt = self._physics.pose3d.rotation()
        self._imu.set_yaw(heading_since_boot)
        self._imu.set_angle_x(tilt.x)
        self._imu.set_angle_y(tilt.y)
        self._imu.set_angle_z(heading_since_boot)
        self._imu.set_gyro_rate_z(self._physics.omega)
        self._imu.set_accel_x(self._acceleration[0])
        self._imu.set_accel_y(self._acceleration[1])

    def _publish_colliders(self) -> None:
        if self._parts == self._published_parts:
            return
        self._published_parts = self._parts
        colliders = {"version": 1, "parts": [part.to_json() for part in self._parts]}
        self.log("robot_colliders", json.dumps(colliders), type_string="json")

    def _publish(self) -> None:
        self._physics.publish()
        pose = self.get_pose()
        self._field.set_robot_pose(pose)
        self.log("Field", self._field)
        self.log("true_pose", pose)
        self.log("robot_pose3d", self._physics.pose3d)
        self.log("contacts", self._physics.contacts, element_type=str)
        self.log("surfaces", self._physics.surfaces, element_type=str)
        self.log("drive_currents", self._drive.currents, element_type=float)
