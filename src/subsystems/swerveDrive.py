from typing import NamedTuple

from phoenix6 import CANBus
from phoenix6.hardware import CANcoder
from wpimath import (
    ChassisVelocities,
    Rotation2d,
    SwerveDrive4Kinematics,
    SwerveModulePosition,
    SwerveModuleVelocity,
    Translation2d,
)

from subsystemBase import SubsystemBase
from subsystems.revMotor import RevMotor, RevMotorConfig
from utils.constants import MODULE_DISTANCE, MOTOR_BUS_ID, PI, TAU
from utils.units import (
    amperes,
    inches_to_meters,
    meters,
    meters_per_second,
    radians,
    rotations,
    seconds,
)

type ModulePositions = tuple[
    SwerveModulePosition,
    SwerveModulePosition,
    SwerveModulePosition,
    SwerveModulePosition,
]
type ModuleVelocities = tuple[
    SwerveModuleVelocity,
    SwerveModuleVelocity,
    SwerveModuleVelocity,
    SwerveModuleVelocity,
]


class SwerveModule:
    """One swerve module: a drive motor, an azimuth (steering) motor, and an absolute encoder (CANcoder) on the azimuth.
    - Motor encoders stay in motor rotations (no conversion factor); this class converts them to meters and module angles.
    """

    # TODO: These are FRC-2026's hardware values, used as placeholders until the 2027 drivetrain is chosen
    WHEEL_DIAMETER: meters = inches_to_meters(4.0)
    WHEEL_CIRCUMFERENCE: meters = WHEEL_DIAMETER * PI
    DRIVE_GEARING: float = 6.12
    AZIMUTH_GEARING: float = 21.4
    NEO_FREE_SPEED_RPM: float = 5676.0
    MAX_VELOCITY: meters_per_second = (
        NEO_FREE_SPEED_RPM / 60.0 / DRIVE_GEARING * WHEEL_CIRCUMFERENCE
    )

    DRIVE_CURRENT_LIMIT: amperes = 40
    # Below this a module is stopped: it drives at zero and doesn't steer
    STOPPED_VELOCITY: meters_per_second = 0.01
    # How much nearer the other way must be before a module switches between driving forward and in reverse
    FLIP_HYSTERESIS: radians = PI / 9  # 20°

    # TODO: Tune on the real robot. kV is the NEO's 1/473 volts per RPM; the acceleration limit roughly matches carpet traction
    DRIVE_CONFIG: RevMotorConfig = (
        RevMotorConfig()
        .set_spark_max_config(current_limit=DRIVE_CURRENT_LIMIT)
        .set_closed_loop_config(p=0.0002)
        .set_feed_forward_config(v=1.0 / 473.0)
        .set_max_motion_config(
            max_velocity=NEO_FREE_SPEED_RPM,
            max_acceleration=12000.0,
            allowed_profile_error=1.0,
        )
    )
    AZIMUTH_CONFIG: RevMotorConfig = (
        RevMotorConfig()
        .set_spark_max_config(current_limit=30)
        .set_closed_loop_config(p=0.15)
    )

    _drive_motor: RevMotor
    _azimuth_motor: RevMotor
    _absolute_encoder: CANcoder
    _location: Translation2d

    def __init__(
        self,
        *,
        drive_motor_id: int,
        azimuth_motor_id: int,
        absolute_encoder_id: int,
        location: Translation2d,
    ) -> None:
        self._drive_motor = RevMotor(device_id=drive_motor_id)
        self._azimuth_motor = RevMotor(device_id=azimuth_motor_id)
        # TODO: Phoenix 27 needs the bus; this assumes the CANcoders share the SPARKs' Systemcore bus. By name, which
        # every Phoenix version takes (an older one on the robot kept a CANPort as the name and failed)
        self._absolute_encoder = CANcoder(
            absolute_encoder_id, CANBus(f"can_s{MOTOR_BUS_ID}")
        )
        self._location = location
        # Whether it's driving in reverse, steered to the opposite of the heading it was asked for
        self._reversed = False

        self._drive_motor.configure(config=self.DRIVE_CONFIG)
        self._azimuth_motor.configure(config=self.AZIMUTH_CONFIG)

        self._drive_motor.set_encoder(0.0)
        self.reset_azimuth_encoder()

    def get_location(self) -> Translation2d:
        """Where the module sits relative to the center of the robot."""
        return self._location

    def get_drive_motor(self) -> RevMotor:
        return self._drive_motor

    def get_azimuth_motor(self) -> RevMotor:
        return self._azimuth_motor

    def get_absolute_encoder(self) -> CANcoder:
        return self._absolute_encoder

    def get_angle(self) -> Rotation2d:
        return Rotation2d.from_rotations(
            self._azimuth_motor.get_position() / self.AZIMUTH_GEARING
        )

    def get_distance(self) -> meters:
        return (
            self._drive_motor.get_position()
            / self.DRIVE_GEARING
            * self.WHEEL_CIRCUMFERENCE
        )

    def get_velocity(self) -> SwerveModuleVelocity:
        speed = (
            self._drive_motor.get_velocity()
            / 60.0
            / self.DRIVE_GEARING
            * self.WHEEL_CIRCUMFERENCE
        )
        return SwerveModuleVelocity(speed, self.get_angle())

    def get_position(self) -> SwerveModulePosition:
        return SwerveModulePosition(self.get_distance(), self.get_angle())

    def set_desired(self, desired: SwerveModuleVelocity) -> SwerveModuleVelocity:
        """Drive the module toward a desired velocity and angle.

        :return: The velocity actually commanded, after optimizing and cosine scaling.
        """
        current_angle = self.get_angle()
        # Asked for no speed, hold the current angle: steering toward a stopped module's last heading chattered
        # when the wheel sat 90° from it, as optimize() picked the heading and its opposite in turn each loop.
        if abs(desired.velocity) < self.STOPPED_VELOCITY:
            self._drive_motor.set_velocity(0.0)
            return SwerveModuleVelocity(0.0, current_angle)

        # Optimize with hysteresis: steer to the heading, or to its opposite and drive in reverse, whichever is
        # nearer, but keep the last choice until the other is nearer by a margin. WPILib's optimize() switches
        # exactly at 90°, and after an abrupt 90° turn the wheel crossed that line every loop, the choice flipped
        # with it, and the robot stalled with its wheels fluttering.
        error = abs((desired.angle - current_angle).radians())  # 0 to π, driving forward
        if self._reversed:
            self._reversed = error > PI / 2 - self.FLIP_HYSTERESIS
        else:
            self._reversed = error > PI / 2 + self.FLIP_HYSTERESIS
        if self._reversed:
            desired = SwerveModuleVelocity(-desired.velocity, desired.angle + Rotation2d(PI))
        # In robotpy 2027 this returns a new SwerveModuleVelocity (in 2026 it modified it in place)
        desired = desired.cosine_scale(current_angle)

        wheel_rps = desired.velocity / self.WHEEL_CIRCUMFERENCE
        self._drive_motor.set_velocity(wheel_rps * self.DRIVE_GEARING * 60.0)

        # Step from the current position by the shortest angle so the azimuth never spins the long way
        # around (no position wrapping is configured on the SPARK).
        delta: rotations = (desired.angle - current_angle).radians() / TAU
        self._azimuth_motor.set_position(
            self._azimuth_motor.get_position() + delta * self.AZIMUTH_GEARING
        )

        return desired

    def stop(self) -> None:
        self._drive_motor.set_velocity(0.0)

    def reset_azimuth_encoder(self) -> None:
        """Seed the azimuth motor's relative encoder from the absolute encoder."""
        module_rotations = self._absolute_encoder.get_absolute_position().value
        self._azimuth_motor.set_encoder(module_rotations * self.AZIMUTH_GEARING)


class SwerveModules(NamedTuple):
    front_left: SwerveModule
    front_right: SwerveModule
    back_left: SwerveModule
    back_right: SwerveModule


class SwerveDrive(SubsystemBase):
    """Owns and controls the swerve drive train of our robot.
    - Includes the `drive` method to tell the robot how it should be driving.
    - Should have getter methods for things that will need to be accessed by the Odometry object, like calculated velocities of the robot or kinematics.
    """

    _modules: SwerveModules
    _kinematics: SwerveDrive4Kinematics
    _desired_velocities: ModuleVelocities
    _period: seconds

    def __init__(self, period: seconds = 0.02) -> None:
        super().__init__()

        self._period = period

        # TODO: CAN IDs are FRC-2026's, used as placeholders
        d = MODULE_DISTANCE
        self._modules = SwerveModules(
            front_left=SwerveModule(
                drive_motor_id=2,
                azimuth_motor_id=1,
                absolute_encoder_id=21,
                location=Translation2d(d, d),
            ),
            front_right=SwerveModule(
                drive_motor_id=4,
                azimuth_motor_id=3,
                absolute_encoder_id=22,
                location=Translation2d(d, -d),
            ),
            back_left=SwerveModule(
                drive_motor_id=6,
                azimuth_motor_id=5,
                absolute_encoder_id=23,
                location=Translation2d(-d, d),
            ),
            back_right=SwerveModule(
                drive_motor_id=8,
                azimuth_motor_id=7,
                absolute_encoder_id=24,
                location=Translation2d(-d, -d),
            ),
        )
        self._kinematics = SwerveDrive4Kinematics(
            *(m.get_location() for m in self._modules)
        )
        self._desired_velocities = (
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
        )

    def periodic(self) -> None:
        self.log(
            "desired_velocities",
            list(self._desired_velocities),
            element_type=SwerveModuleVelocity,
        )
        self.log(
            "measured_velocities",
            [m.get_velocity() for m in self._modules],
            element_type=SwerveModuleVelocity,
        )
        self.log(
            "measured_positions",
            list(self.get_module_positions()),
            element_type=SwerveModulePosition,
        )

    def disabled(self) -> None:
        for module in self._modules:
            module.stop()

    def drive(self, velocities: ChassisVelocities) -> None:
        """Drive the robot with robot-relative velocities."""
        # Discretizing keeps the robot moving in a straight line while it rotates
        velocities = velocities.discretize(self._period)
        module_velocities = SwerveDrive4Kinematics.desaturate_wheel_velocities(
            self._kinematics.to_swerve_module_velocities(velocities),
            SwerveModule.MAX_VELOCITY,
        )
        fl, fr, bl, br = (
            module.set_desired(desired)
            for module, desired in zip(self._modules, module_velocities, strict=True)
        )
        self._desired_velocities = (fl, fr, bl, br)

    def get_modules(self) -> SwerveModules:
        return self._modules

    def get_kinematics(self) -> SwerveDrive4Kinematics:
        return self._kinematics

    def get_module_positions(self) -> ModulePositions:
        fl, fr, bl, br = (m.get_position() for m in self._modules)
        return (fl, fr, bl, br)
