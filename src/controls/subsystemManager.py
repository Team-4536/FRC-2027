from dataclasses import dataclass
from typing import NamedTuple

from commands2 import cmd

from controls.autos import Autos
from controls.inputs import Inputs
from subsystems.shooter import Shooter
from subsystems.swerveDrive import SwerveDrive
from subsystems.turret import Turret
from telem.cameraManager import CameraManager
from telem.odometry import Odometry


class Subsystems(NamedTuple):
    shooter: Shooter
    swerve_drive: SwerveDrive
    turret: Turret


@dataclass
class SubsystemManager:
    subsystems: Subsystems
    cameras: CameraManager
    odometry: Odometry
    inputs: Inputs
    autos: Autos

    def __post_init__(self) -> None:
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

    def disabled(self) -> None:
        for s in self.subsystems:
            s.disabled()
