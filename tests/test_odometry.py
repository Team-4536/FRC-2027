"""Tests for odometry's field clamp (telem/odometry.py)."""

from wpilib import Timer
from wpimath import (
    Pose2d,
    Rotation2d,
    SwerveDrive4Kinematics,
    SwerveModulePosition,
    Translation2d,
)

from telem.fieldGeometry import FieldGeometry
from telem.odometry import Odometry
from utils.constants import BUMPER_LENGTH

HALF = BUMPER_LENGTH / 2
D = 0.276
KINEMATICS = SwerveDrive4Kinematics(
    Translation2d(D, D),
    Translation2d(D, -D),
    Translation2d(-D, D),
    Translation2d(-D, -D),
)


def wheels(distance: float) -> tuple[SwerveModulePosition, ...]:
    return tuple(SwerveModulePosition(distance, Rotation2d()) for _ in range(4))


def make_odometry(x: float) -> Odometry:
    return Odometry(
        can_id=31,
        swerve_kinematics=KINEMATICS,
        swerve_module_positions=wheels(0.0),  # type: ignore[arg-type]
        init_pose=Pose2d(x, 4.0, Rotation2d.from_degrees(180)),
        field=FieldGeometry.load(),
    )


def test_odometry_stays_inside_the_blue_wall() -> None:
    # Facing the blue wall from 1 m out (the gyro reads 0 from power-on), the wheels report 2 m of travel
    odometry = make_odometry(1.0)
    for step in range(1, 21):
        odometry.update_pose_estimator(Rotation2d(), wheels(0.1 * step))  # type: ignore[arg-type]
    assert abs(odometry.get_pose().x - HALF) < 0.02
    assert abs(odometry.get_pose().y - 4.0) < 0.01  # along the wall is untouched


def test_clamp_survives_a_late_vision_measurement() -> None:
    # A vision frame captured before the clamps makes the pose estimator drop them (and the wheels' 2 m of slip
    # comes back); odometry re-clamps right away, and the next loop finishes the job.
    odometry = make_odometry(1.0)
    odometry.update_pose_estimator(Rotation2d(), wheels(0.0))  # type: ignore[arg-type]
    captured = Timer.get_monotonic_timestamp()
    for step in range(1, 21):
        odometry.update_pose_estimator(Rotation2d(), wheels(0.1 * step))  # type: ignore[arg-type]
    odometry.add_vision_measurement(
        Pose2d(1.0, 4.0, Rotation2d.from_degrees(180)), captured, (1.0, 1.0, 1.0)
    )
    assert odometry.get_pose().x > HALF - 0.05
    odometry.update_pose_estimator(Rotation2d(), wheels(2.0))  # type: ignore[arg-type]
    assert abs(odometry.get_pose().x - HALF) < 0.02


def test_no_field_means_no_clamp() -> None:
    odometry = Odometry(
        can_id=31,
        swerve_kinematics=KINEMATICS,
        swerve_module_positions=wheels(0.0),  # type: ignore[arg-type]
        init_pose=Pose2d(1.0, 4.0, Rotation2d.from_degrees(180)),
    )
    odometry.update_pose_estimator(Rotation2d(), wheels(2.0))  # type: ignore[arg-type]
    assert odometry.get_pose().x < 0.0
