"""Tests for odometry (telem/odometry.py): the field clamp and out-of-order vision."""

import time
from pathlib import Path

from ntcore import NetworkTableInstance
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
from utils.constants import BUMPER_LENGTH, FIELD_LENGTH

HALF = BUMPER_LENGTH / 2
# WPILib 2027's field frame: the origin at the middle, +x toward the blue wall
BLUE_WALL = FIELD_LENGTH / 2
ALONG_WALL = 0.0345  # y, a little left of the middle as the blue drivers see it
# Walls only: these tests drive at the blue wall where the default field has its tower
PERIMETER = Path(__file__).parent.parent / "src/telem/fieldLayouts/perimeter2026.json"
D = 0.276
KINEMATICS = SwerveDrive4Kinematics(
    Translation2d(D, D),
    Translation2d(D, -D),
    Translation2d(-D, D),
    Translation2d(-D, -D),
)


def wheels(distance: float) -> tuple[SwerveModulePosition, ...]:
    return tuple(SwerveModulePosition(distance, Rotation2d()) for _ in range(4))


def make_odometry(from_wall: float) -> Odometry:
    """Facing the blue wall, `from_wall` meters out."""
    return Odometry(
        can_id=31,
        swerve_kinematics=KINEMATICS,
        swerve_module_positions=wheels(0.0),  # type: ignore[arg-type]
        init_pose=Pose2d(BLUE_WALL - from_wall, ALONG_WALL, Rotation2d()),
        field=FieldGeometry.load(PERIMETER),
    )


def test_odometry_stays_inside_the_blue_wall() -> None:
    # Facing the blue wall from 1 m out (the gyro reads 0 from power-on), the wheels report 2 m of travel
    odometry = make_odometry(1.0)
    for step in range(1, 21):
        odometry.update_pose_estimator(Rotation2d(), wheels(0.1 * step))  # type: ignore[arg-type]
    assert abs(odometry.get_pose().x - (BLUE_WALL - HALF)) < 0.02
    assert abs(odometry.get_pose().y - ALONG_WALL) < 0.01  # along the wall is untouched


def test_clamp_survives_a_late_vision_measurement() -> None:
    # A vision frame captured before the clamps makes the pose estimator drop them (and the wheels' 2 m of slip
    # comes back); odometry re-clamps right away, and the next loop finishes the job.
    odometry = make_odometry(1.0)
    odometry.update_pose_estimator(Rotation2d(), wheels(0.0))  # type: ignore[arg-type]
    captured = Timer.get_monotonic_timestamp()
    for step in range(1, 21):
        odometry.update_pose_estimator(Rotation2d(), wheels(0.1 * step))  # type: ignore[arg-type]
    odometry.add_vision_measurement(
        Pose2d(BLUE_WALL - 1.0, ALONG_WALL, Rotation2d()), captured, (1.0, 1.0, 1.0)
    )
    assert odometry.get_pose().x < BLUE_WALL - HALF + 0.05
    odometry.update_pose_estimator(Rotation2d(), wheels(2.0))  # type: ignore[arg-type]
    assert abs(odometry.get_pose().x - (BLUE_WALL - HALF)) < 0.02


def test_no_field_means_no_clamp() -> None:
    odometry = Odometry(
        can_id=31,
        swerve_kinematics=KINEMATICS,
        swerve_module_positions=wheels(0.0),  # type: ignore[arg-type]
        init_pose=Pose2d(1.0, 4.0, Rotation2d.from_degrees(180)),
    )
    odometry.update_pose_estimator(Rotation2d(), wheels(2.0))  # type: ignore[arg-type]
    assert odometry.get_pose().x < 0.0


def vision_in_order(reorder: bool, newest_first: bool) -> Pose2d:
    """A still robot at the origin gets two vision frames: one saying x = 1, then an older one saying y = 1."""
    Odometry.REORDER_VISION = reorder
    try:
        odometry = Odometry(
            can_id=31,
            swerve_kinematics=KINEMATICS,
            swerve_module_positions=wheels(0.0),  # type: ignore[arg-type]
            init_pose=Pose2d(),
        )
        times = []
        for _ in range(8):
            odometry.update_pose_estimator(Rotation2d(), wheels(0.0))  # type: ignore[arg-type]
            times.append(Timer.get_monotonic_timestamp())
            time.sleep(0.005)
        older = (Pose2d(0.0, 1.0, Rotation2d()), times[3], (0.05, 0.05, 1e6))
        newer = (Pose2d(1.0, 0.0, Rotation2d()), times[6], (0.05, 0.05, 1e6))
        for pose, timestamp, std_devs in (
            (newer, older) if newest_first else (older, newer)
        ):
            odometry.add_vision_measurement(pose, timestamp, std_devs)
        return odometry.get_pose()
    finally:
        Odometry.REORDER_VISION = True


def test_late_vision_frame_without_reordering_erases_the_newer_one() -> None:
    assert abs(vision_in_order(reorder=False, newest_first=True).x) < 0.01


def test_late_vision_frame_with_reordering_matches_capture_order() -> None:
    in_order = vision_in_order(reorder=True, newest_first=False)
    late = vision_in_order(reorder=True, newest_first=True)
    assert in_order.x > 0.5
    assert abs(late.x - in_order.x) < 0.01
    assert abs(late.y - in_order.y) < 0.01


def test_on_blocks_holds_the_pose_and_drives_on_from_there() -> None:
    # Up on blocks (set over NetworkTables, as a dashboard would), the wheels turn 2 m but the robot stays put;
    # back on the floor, the next wheel travel moves it from where it was held, with no jump.
    odometry = make_odometry(5.0)
    on_blocks = (
        NetworkTableInstance.get_default()
        .get_boolean_topic("/Telemetry/telemetry/Odometry/on_blocks")
        .publish()
    )
    on_blocks.set(True)
    for step in range(1, 21):
        odometry.update_pose_estimator(Rotation2d(), wheels(0.1 * step))  # type: ignore[arg-type]
    assert odometry.is_on_blocks()
    assert abs(odometry.get_pose().x - (BLUE_WALL - 5.0)) < 0.001
    on_blocks.set(False)
    odometry.update_pose_estimator(Rotation2d(), wheels(2.5))  # type: ignore[arg-type]
    assert not odometry.is_on_blocks()
    assert abs(odometry.get_pose().x - (BLUE_WALL - 4.5)) < 0.001  # 0.5 m more, facing +x
    on_blocks.close()
