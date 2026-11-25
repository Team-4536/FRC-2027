from wpimath import (
    ChassisVelocities,
    Rotation2d,
    SwerveDrive4Kinematics,
    SwerveModulePosition,
    SwerveModuleVelocity,
    Translation2d,
)

from subsystemBase import SubsystemBase
from subsystems.revMotor import RevMotorConfig, SparkBaseConfig
from subsystems.swerveModule import SwerveModule, SwerveModules
from utils import get_contributed_rotation, get_tangent_angle
from utils.constants import NEAR_ZERO
from utils.units import inches_to_meters, meters, meters_per_second, radians_per_second


class SwerveDrive(SubsystemBase):
    """Owns and controls the swerve drive train of our robot.
    - Includes the `drive` method to tell the robot how it should be driving.
    - Should have getter methods for things that will need to be accessed by the Odometry object, like calculated velocities of the robot or kinematics.
    """

    MAX_MODULE_VELOCITY: meters_per_second = 5.5
    ROBOT_RADIUS = inches_to_meters(Translation2d(11, 11).norm())

    DRIVE_CONFIG: SparkBaseConfig = (
        RevMotorConfig()
        .set_spark_max_config(
            current_limit=40,
            idle_break=False,
        )
        .set_closed_loop_config(
            p=0.00019,
        )
        .set_feed_forward_config(v=0.00205)
        .set_max_motion_config(
            max_velocity=2000.0, max_acceleration=50000.0, allowed_profile_error=1.0
        )
        .get_spark_base_config()
    )

    AZIMUTH_CONFIG: SparkBaseConfig = (
        RevMotorConfig()
        .set_spark_max_config(
            current_limit=40,
            inverted=True,
            idle_break=False,
        )
        .set_closed_loop_config(
            p=0.15,
            input_wrapping_min=-SwerveModule.AZIMUTH_GEARING / 2.0,
            input_wrapping_max=SwerveModule.AZIMUTH_GEARING / 2.0,
        )
        .set_max_motion_config(
            max_velocity=500.0, max_acceleration=10000.0, allowed_profile_error=0.2
        )
        .get_spark_base_config()
    )

    DISABLED_DRIVE_CONFIG: SparkBaseConfig = (
        RevMotorConfig()
        .set_spark_max_config(current_limit=40, inverted=False, idle_break=False)
        .get_spark_base_config()
    )

    _kinematics: SwerveDrive4Kinematics
    _modules: SwerveModules
    _swerve_velocities: tuple[
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
        SwerveModuleVelocity,
    ]

    def __init__(
        self,
        *,
        fl_drive_id: int,
        fr_drive_id: int,
        bl_drive_id: int,
        br_drive_id: int,
        fl_azimuth_id: int,
        fr_azimuth_id: int,
        bl_azimuth_id: int,
        br_azimuth_id: int,
        fl_encoder_id: int,
        fr_encoder_id: int,
        bl_encoder_id: int,
        br_encoder_id: int,
        module_dist: meters,
    ) -> None:
        super().__init__()

        self._modules = SwerveModules(
            SwerveModule(
                drive_motor_id=fl_drive_id,
                azimuth_motor_id=fl_azimuth_id,
                azimuth_encoder_id=fl_encoder_id,
                position=Translation2d(module_dist, module_dist),
            ),
            SwerveModule(
                drive_motor_id=fr_drive_id,
                azimuth_motor_id=fr_azimuth_id,
                azimuth_encoder_id=fr_encoder_id,
                position=Translation2d(module_dist, -module_dist),
            ),
            SwerveModule(
                drive_motor_id=bl_drive_id,
                azimuth_motor_id=bl_azimuth_id,
                azimuth_encoder_id=bl_encoder_id,
                position=Translation2d(-module_dist, module_dist),
            ),
            SwerveModule(
                drive_motor_id=br_drive_id,
                azimuth_motor_id=br_azimuth_id,
                azimuth_encoder_id=br_encoder_id,
                position=Translation2d(-module_dist, -module_dist),
            ),
        )

        self._kinematics = SwerveDrive4Kinematics(*(m.distance for m in self._modules))
        self._swerve_velocities = (
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
            SwerveModuleVelocity(),
        )

        self._modules.configure_drive_motors(config=self.DRIVE_CONFIG)
        self._modules.configure_azimuth_motors(config=self.AZIMUTH_CONFIG)

    def drive(self, chassis_velocities: ChassisVelocities) -> None:
        module_velocities = self._kinematics.to_swerve_module_velocities(
            chassis_velocities
        )

        self._swerve_velocities = SwerveDrive4Kinematics.desaturate_wheel_velocities(
            module_velocities, chassis_velocities, *((self.MAX_MODULE_VELOCITY,) * 3)
        )

        for module, state in zip(self._modules, self._swerve_velocities, strict=False):
            optimized_state = state.optimize(module.module_position.angle)
            scaled_state = optimized_state.cosine_scale(module.azimuth_rotation)

            module.set_drive(scaled_state.velocity)
            module.set_azimuth(scaled_state.angle)

    def publish(self) -> None:
        self.log("swerve_desired_velocities", self._swerve_velocities)
        self.log(
            "swerve_current_velocities",
            (module.drive_velocity for module in self._modules),
        )

    def get_drive_velocities(self, module: SwerveModule) -> Translation2d:
        speed = module.drive_velocity
        angle = module.azimuth_rotation
        if abs(speed) < NEAR_ZERO:
            return Translation2d()
        return Translation2d(distance=speed, angle=angle)

    def get_linear_velocity(self, robot_rotation: Rotation2d) -> Translation2d:
        vector = Translation2d()

        for module in self._modules:
            vector += self.get_drive_velocities(module)

        if vector.norm() < NEAR_ZERO:
            return Translation2d()

        vector /= 4

        return vector.rotate_by(robot_rotation)

    def get_angular_velocity(self) -> radians_per_second:
        total = 0.0
        for module in self._modules:
            tan_vel = get_tangent_angle(module.distance)
            total += get_contributed_rotation(
                tan_vel,
                self.get_drive_velocities(module),
            )

        return total / (4 * self.ROBOT_RADIUS)

    def get_kinematics(self) -> SwerveDrive4Kinematics:
        return self._kinematics

    def get_module_positions(
        self,
    ) -> tuple[
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
    ]:
        modules = self._modules
        return (
            modules[0].module_position,
            modules[1].module_position,
            modules[2].module_position,
            modules[3].module_position,
        )

    def disabled(self) -> None:
        for module in self._modules:
            module.stop_module()
