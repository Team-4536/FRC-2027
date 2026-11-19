from commands2.button import CommandXboxController
from wpimath import ChassisVelocities, Rotation2d

from subsystems.swerveDrive import SwerveDrive
from utils import CircularScalar, Scalar


class Inputs:
    _drive_ctrlr: CommandXboxController
    _mech_ctrlr: CommandXboxController

    _linear_drive_scalar: Scalar
    _circular_drive_scalar: CircularScalar
    _linear_scalar: Scalar

    def __init__(self, drivePort: int = 0, mechPort: int = 1) -> None:
        self._drive_ctrlr = CommandXboxController(drivePort)
        self._mech_ctrlr = CommandXboxController(mechPort)

        self._linear_drive_scalar = Scalar()
        self._circular_drive_scalar = CircularScalar()
        self._linear_scalar = Scalar()

    def periodic(self) -> None:
        pass

    def calculate_drive(self, gyro_angle: Rotation2d) -> ChassisVelocities:
        vx, vy = self._circular_drive_scalar.scale(
            x=-self._drive_ctrlr.get_left_y(),
            y=-self._drive_ctrlr.get_left_x(),
        )

        omega = self._linear_drive_scalar(self._drive_ctrlr.get_right_x())

        return ChassisVelocities(vx, vy, omega).to_robot_relative(gyro_angle)
