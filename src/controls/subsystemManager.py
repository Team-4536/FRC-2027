from collections.abc import Iterable
from dataclasses import dataclass, fields
from typing import NamedTuple

import commands2

from controls.autos import Autos
from controls.inputs import Inputs
from subsystemBase import SubsystemBase
from subsystems.swerveDrive import SwerveDrive
from telem.odometry import Odometry
from telem.vision import Vision


class RobotSubsystems(NamedTuple):
    """The list of each of our physic subsystems (i.e. subsysems that controls or owns a physical component of our robot).
    - This list should not include any subsystem object, as some subsystem objects are not physical subsystems.
    """

    swerve_drive: SwerveDrive


@dataclass
class SubsystemManager:
    """Owns and runs."""

    subsystems: RobotSubsystems
    odometry: Odometry
    vision: Vision
    inputs: Inputs
    autos: Autos

    def __post_init__(self) -> None:
        """Define and schedule all of the commands to run during teleop.
        - Commands should call local, private method to organize the code.
        """
        swerve_drive = self.subsystems.swerve_drive
        swerve_drive.set_default_command(swerve_drive.run(self._drive_teleop))
        self.inputs.heading_correction().on_true(
            commands2.cmd.run_once(self._correct_heading).ignoring_disable(True)
        )

    def get_subsystems(self) -> Iterable[SubsystemBase]:
        subsystems = list(self.subsystems)

        for field in fields(self):
            attr = getattr(self, field.name)
            if isinstance(attr, SubsystemBase):
                subsystems.append(attr)

        return subsystems

    def update_odometry(self) -> None:
        """Must run every loop, including while disabled, before any commands use the robot's pose."""
        self.odometry.update_pose_estimator(
            gyro_angle=self.odometry.get_gyro_angle(),
            wheel_positions=self.subsystems.swerve_drive.get_module_positions(),
        )

    def disabled(self) -> None:
        for subsystem in self.get_subsystems():
            subsystem.disabled()

    def _drive_teleop(self) -> None:
        self.subsystems.swerve_drive.drive(
            self.inputs.calculate_drive(self.odometry.get_pose().rotation())
        )

    def _correct_heading(self) -> None:
        """The driver says the robot is facing away from our driver station."""
        self.odometry.reset_heading(self.inputs.driver_forward())
