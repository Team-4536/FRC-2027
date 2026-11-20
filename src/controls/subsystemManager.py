from collections.abc import Iterable
from dataclasses import dataclass, fields
from typing import NamedTuple

from commands2 import cmd

from controls.autos import Autos
from controls.inputs import Inputs
from subsystemBase import SubsystemBase
from subsystems.shooter import Shooter
from subsystems.swerveDrive import SwerveDrive
from subsystems.turret import Turret
from telem.odometry import Odometry


class RobotSubsystems(NamedTuple):
    """The list of each of our physic subsystems (i.e. subsysems that controls or owns a physical component of our robot).
    - This list should not include any subsystem object, as some subsystem objects are not physical subsystems.
    """

    shooter: Shooter
    swerve_drive: SwerveDrive
    turret: Turret


@dataclass
class SubsystemManager:
    """Owns and runs."""

    subsystems: RobotSubsystems
    odometry: Odometry
    inputs: Inputs
    autos: Autos

    def __post_init__(self) -> None:
        """Defines and schedules all of the commands to run during teleop.
        - Commands should call local, private method to organize the code.
        """
        drive_command = cmd.run(
            self._drive_swerve_drive,
            self.subsystems.swerve_drive,
        )

        odometry_command = cmd.run(
            self._update_odometry,
            self.odometry,
        ).ignoring_disable(True)

        self.odometry.set_default_command(odometry_command)
        self.subsystems.swerve_drive.set_default_command(drive_command)

    def _update_odometry(self) -> None:
        odom = self.odometry
        drive = self.subsystems.swerve_drive

        odom.update_gyro(drive.get_angular_velocity())
        odom.update_pose_estimator(
            odom.get_gyro_angle(),
            drive.get_module_positions(),
        )

    def _drive_swerve_drive(self) -> None:
        self.subsystems.swerve_drive.drive(
            self.inputs.calculate_drive(self.odometry.get_gyro_angle())
        )

    def get_subsystems(self) -> Iterable[SubsystemBase]:
        subsystems = list(self.subsystems)

        for field in fields(self):
            attr = getattr(self, field.name)
            if isinstance(attr, SubsystemBase):
                subsystems.append(attr)

        return subsystems

    def disabled(self) -> None:
        for subsystem in self.get_subsystems():
            subsystem.disabled()
