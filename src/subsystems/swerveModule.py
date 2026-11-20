from phoenix6 import CANBus
from phoenix6.hardware import CANcoder
from wpimath import Rotation2d, SwerveModulePosition, Translation2d

from subsystems.revMotor import RevMotor, SparkBaseConfig
from utils.constants import PI, TAU
from utils.units import meters, meters_per_second


class SwerveModule:
    WHEEL_CIRCUMFERENCE: meters = 0.1016 * PI
    DRIVE_GEARING: float = 6.12
    AZIMUTH_GEARING: float = 21.4285714286

    _drive_motor: RevMotor
    _azimuth_motor: RevMotor
    _absolute_encoder: CANcoder

    _translation: Translation2d

    def __init__(
        self,
        *,
        drive_motor_id: int,
        azimuth_motor_id: int,
        azimuth_encoder_id: int,
        position: Translation2d,
    ) -> None:
        super().__init__()

        self._drive_motor = RevMotor(device_id=drive_motor_id)
        self._azimuth_motor = RevMotor(device_id=azimuth_motor_id)
        self._absolute_encoder = CANcoder(device_id=azimuth_encoder_id, canbus=CANBus())

        self._translation = position

        self._drive_motor.set_position(0)
        self.reset_azimuth_encoder()

    @property
    def drive_distance(self) -> meters:
        motor_rot = self._drive_motor.get_position()
        wheel_rot = motor_rot / self.DRIVE_GEARING
        return wheel_rot * self.WHEEL_CIRCUMFERENCE

    @property
    def drive_velocity(self) -> meters_per_second:
        motor_rps = self._drive_motor.get_velocity() / 60.0
        wheel_rps = motor_rps / self.DRIVE_GEARING
        return wheel_rps * self.WHEEL_CIRCUMFERENCE

    @property
    def azimuth_rotation(self) -> Rotation2d:
        module_rot = self._azimuth_motor.get_position() / self.AZIMUTH_GEARING
        return Rotation2d.from_rotations(module_rot)

    @property
    def absolute_azimuth_rotation(self) -> Rotation2d:
        module_rot = self._absolute_encoder.get_absolute_position().value
        return Rotation2d.from_rotations(module_rot)

    @property
    def module_position(self) -> SwerveModulePosition:
        return SwerveModulePosition(
            distance=self.drive_distance,
            angle=self.azimuth_rotation,
        )

    def configure_drive_motor(self, *, config: SparkBaseConfig) -> None:
        self._drive_motor.configure(config=config)

    def configure_azimuth_motor(self, *, config: SparkBaseConfig) -> None:
        self._azimuth_motor.configure(config=config)

    @property
    def distance(self) -> Translation2d:
        return self._translation

    def set_position(self, x: float, y: float) -> None:
        self._translation = Translation2d(x, y)

    def set_drive(self, velocity: meters_per_second) -> None:
        wheel_rps = velocity / self.WHEEL_CIRCUMFERENCE
        motor_rps = wheel_rps * self.DRIVE_GEARING
        motor_rpm = motor_rps * 60.0
        self._drive_motor.set_velocity(motor_rpm)

    def set_azimuth(self, angle: Rotation2d) -> None:
        motor_rot = self.AZIMUTH_GEARING * angle.radians() / TAU
        self._azimuth_motor.set_position(motor_rot)

    def stop_module(self) -> None:
        self._drive_motor.stop_motor()
        self._azimuth_motor.stop_motor()

    def reset_azimuth_encoder(self) -> None:
        abs_rot = self.absolute_azimuth_rotation.radians() / TAU
        motor_rot = abs_rot * self.AZIMUTH_GEARING
        self._azimuth_motor.set_encoder(motor_rot)
