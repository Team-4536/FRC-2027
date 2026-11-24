from bisect import insort

from wpilib import Field2d, Timer
from wpimath import (
    Pose2d,
    Rotation2d,
    SwerveDrive4Kinematics,
    SwerveDrive4PoseEstimator,
    SwerveModulePosition,
)

from subsystemBase import SubsystemBase
from telem.fieldGeometry import FieldGeometry
from telem.gyroscope import Gyroscope
from utils.constants import BUMPER_LENGTH, BUMPER_WIDTH, ROBOT_HEIGHT
from utils.units import meters, seconds


class Odometry(SubsystemBase):
    """Owns all of the odometry information of the robot, including the gyroscope and the robot's estimated position.
    - `update_pose_estimator` must be called every loop to keep it up-to-date. It should also run while the robot is disabled.
    - Given the field's geometry, it won't believe the robot is inside a wall: wheels that slip against a wall would
      otherwise carry the estimate through it. Publishes how often that happened (`field_clamps`).
    - Vision measurements may arrive out of capture order (see `REORDER_VISION`). Publishes how often a late one
      was put back in order (`vision_reorders`).
    """

    # The clamp is applied like a very trusted position measurement (x and y in meters; the heading is left alone)
    # rather than with reset_pose(), which would throw away the history that vision latency compensation needs.
    FIELD_CLAMP_STD_DEVS = (0.001, 0.001, 1e6)
    FIELD_CLAMP_TOLERANCE: meters = 0.01

    # WPILib's pose estimator drops every vision measurement newer than one it's given, so a frame that arrives late
    # (from a slower camera, say) erases fresher corrections. With this on, odometry remembers recent measurements
    # and re-adds the newer ones after a late one: the same result as receiving them in capture order.
    REORDER_VISION = True
    VISION_HISTORY: seconds = (
        1.5  # how far back the pose estimator can apply a measurement
    )

    _gyro: Gyroscope
    _pose_estimator: SwerveDrive4PoseEstimator
    _odom_field: Field2d
    _field: FieldGeometry | None
    _field_clamps: int
    _recent_vision: list[tuple[seconds, Pose2d, tuple[float, float, float]]]
    _vision_reorders: int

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
        field: FieldGeometry | None = None,
    ) -> None:
        super().__init__()

        self._field = field
        self._field_clamps = 0
        self._recent_vision = []  # sorted by capture time
        self._vision_reorders = 0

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
        self._keep_inside_field()
        self._odom_field.set_robot_pose(self.get_pose())
        self._publish_field()
        self.log("field_clamps", self._field_clamps)
        self.log("vision_reorders", self._vision_reorders)

    def _keep_inside_field(self) -> None:
        if self._field is None:
            return
        pose = self.get_pose()
        inside, _ = self._field.resolve(pose, BUMPER_LENGTH, BUMPER_WIDTH, ROBOT_HEIGHT)
        if (
            inside.translation().distance(pose.translation())
            > self.FIELD_CLAMP_TOLERANCE
        ):
            self._pose_estimator.add_vision_measurement(
                inside, Timer.get_monotonic_timestamp(), self.FIELD_CLAMP_STD_DEVS
            )
            self._field_clamps += 1

    def add_vision_measurement(
        self,
        pose: Pose2d,
        timestamp: seconds,
        std_devs: tuple[float, float, float],
    ) -> None:
        """Correct the estimate with a vision pose, captured at `timestamp` (Timer.get_monotonic_timestamp()'s clock).
        `std_devs` are x and y in meters and heading in radians; larger means trusted less.
        """
        oldest_usable = Timer.get_monotonic_timestamp() - self.VISION_HISTORY
        self._recent_vision = [m for m in self._recent_vision if m[0] >= oldest_usable]

        self._pose_estimator.add_vision_measurement(pose, timestamp, std_devs)
        if self.REORDER_VISION:
            newer = [m for m in self._recent_vision if m[0] > timestamp]
            for newer_timestamp, newer_pose, newer_std_devs in newer:
                self._pose_estimator.add_vision_measurement(
                    newer_pose, newer_timestamp, newer_std_devs
                )
            if newer:
                self._vision_reorders += 1
        insort(self._recent_vision, (timestamp, pose, std_devs), key=lambda m: m[0])

        # The pose estimator also dropped the field clamp (it's newer), so redo it
        self._keep_inside_field()

    def reset_pose(self, pose: Pose2d) -> None:
        """Tell odometry where the robot is (e.g. a known starting position)."""
        self._pose_estimator.reset_pose(pose)
        self._recent_vision = []  # the pose estimator forgets them too

    def reset_heading(self, heading: Rotation2d) -> None:
        """Tell odometry which way the robot faces on the field, keeping its position."""
        self._pose_estimator.reset_rotation(heading)
        self._recent_vision = []  # the pose estimator forgets them too

    def get_gyro_angle(self) -> Rotation2d:
        return self._gyro.getRotation2d()

    def get_pose(self) -> Pose2d:
        return self._pose_estimator.get_estimated_position()

    def disabled(self) -> None:
        pass

    def _publish_field(self) -> None:
        self.log("field", self._odom_field)
