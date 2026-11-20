from commands2.button import CommandXboxController
from wpimath import ChassisVelocities, Rotation2d

from utils import CircularScalar, Scalar


class Inputs:
    """Owns the XBox controller object and calculated what subsystems should be doing what during teleop."""

    _drive_ctrlr: CommandXboxController
    _mech_ctrlr: CommandXboxController

    _linear_drive_scalar: Scalar
    _circular_drive_scalar: CircularScalar
    _linear_scalar: Scalar

    def __init__(self, drive_port: int = 0, mech_port: int = 1) -> None:
        self._drive_ctrlr = CommandXboxController(drive_port)
        self._mech_ctrlr = CommandXboxController(mech_port)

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
