from wpilib import Field2d
from wpimath import (
    Pose2d,
    Rotation2d,
    SwerveDrive4Kinematics,
    SwerveDrive4PoseEstimator,
    SwerveModulePosition,
)

from subsystemBase import SubsystemBase
from telem.gyroscope import Gyroscope
from utils.units import seconds


class Odometry(SubsystemBase):
    """Owns all of the odometry information of the robot, including the gyroscope and the robot's estimated position.
    - `update_pose_estimator` must be called every loop to keep it up-to-date. It should also run while the robot is disabled.
    """

    _gyro: Gyroscope
    _pose_estimator: SwerveDrive4PoseEstimator
    _odom_field: Field2d

    def __init__(
        self,
        can_id: int,
        swerve_kinematics: SwerveDrive4Kinematics,
        swerve_module_positions: tuple[
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
        ],
        init_pose: Pose2d,
    ) -> None:
        super().__init__()

        self._gyro = Gyroscope(can_id)
        self._pose_estimator = SwerveDrive4PoseEstimator(
            swerve_kinematics,
            self._gyro.getRotation2d(),
            swerve_module_positions,
            init_pose,
        )
        self._odom_field = Field2d()
        self._publish_field()

    def update_pose_estimator(
        self,
        gyro_angle: Rotation2d,
        wheel_positions: tuple[
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
            SwerveModulePosition,
        ],
    ) -> None:
        self._pose_estimator.update(
            gyro_angle=gyro_angle, wheel_positions=wheel_positions
        )
        self._odom_field.set_robot_pose(self.get_pose())
        self._publish_field()

    def add_vision_measurement(
        self,
        pose: Pose2d,
        timestamp: seconds,
        std_devs: tuple[float, float, float],
    ) -> None:
        """Correct the estimate with a vision pose, captured at `timestamp` (Timer.get_monotonic_timestamp()'s clock).
        `std_devs` are x and y in meters and heading in radians; larger means trusted less.
        """
        self._pose_estimator.add_vision_measurement(pose, timestamp, std_devs)

    def reset_pose(self, pose: Pose2d) -> None:
        """Tell odometry where the robot is (e.g. a known starting position)."""
        self._pose_estimator.reset_pose(pose)

    def get_gyro_angle(self) -> Rotation2d:
        return self._gyro.getRotation2d()

    def get_pose(self) -> Pose2d:
        return self._pose_estimator.get_estimated_position()

    def disabled(self) -> None:
        pass

    def _publish_field(self) -> None:
        self.log("field", self._odom_field)
