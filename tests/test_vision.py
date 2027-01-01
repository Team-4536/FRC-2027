"""Tests for vision trust rules (telem/vision.py) and simulated tag visibility (sim/visionSim.py)."""

from wpimath import Pose2d, Pose3d, Rotation2d, Rotation3d, Translation3d

from telem.fieldGeometry import ConvexPolygon, FieldGeometry
from sim.visionSim import VisionSim
from telem.vision import CAMERAS, Vision, VisionEstimate, load_tag_layout


class FakeOdometry:
    def __init__(self, pose: Pose2d = Pose2d(3.0, 4.0, Rotation2d())) -> None:
        self.measurements: list[tuple[Pose2d, float, tuple[float, float, float]]] = []
        self.pose = pose

    def get_pose(self) -> Pose2d:
        return self.pose

    def add_vision_measurement(
        self, pose: Pose2d, timestamp: float, std_devs: tuple[float, float, float]
    ) -> None:
        self.measurements.append((pose, timestamp, std_devs))


def estimate(
    x: float = 3.0,
    y: float = 4.0,
    z: float = 0.0,
    tags: tuple[int, ...] = (31, 32),
    distance: float = 2.0,
    ambiguity: float = 0.0,
) -> VisionEstimate:
    return VisionEstimate(
        "cam",
        Pose3d(Translation3d(x, y, z), Rotation3d()),
        1.5,
        tags,
        distance,
        ambiguity,
    )


def make_vision() -> tuple[Vision, FakeOdometry]:
    odometry = FakeOdometry()
    return Vision(odometry), odometry  # type: ignore[arg-type]


def test_layout_has_the_2026_tags() -> None:
    tags = load_tag_layout()
    assert len(tags) == 32
    assert abs(tags[31].y - 0.2885) < 0.001  # WPILib 2027's field frame: the origin at the middle


def test_multi_tag_is_accepted_with_distance_scaled_std_devs() -> None:
    vision, odometry = make_vision()
    assert vision.add_estimate(estimate(distance=3.0))
    _, timestamp, std_devs = odometry.measurements[0]
    assert timestamp == 1.5
    scale = 1 + 3.0**2 / Vision.DISTANCE_SCALE
    assert std_devs == tuple(v * scale for v in Vision.MULTI_TAG_STD_DEVS)


def test_untrustworthy_estimates_are_rejected() -> None:
    vision, odometry = make_vision()
    assert not vision.add_estimate(estimate(x=-9.0))  # off the field (the red wall is at -8.27)
    assert not vision.add_estimate(estimate(z=1.0))  # off the floor
    assert not vision.add_estimate(estimate(tags=(31,), ambiguity=0.4))
    assert not vision.add_estimate(estimate(tags=(31,), distance=6.0))
    assert not vision.add_estimate(estimate(tags=()))
    assert odometry.measurements == []
    assert vision.add_estimate(estimate(tags=(31,), distance=2.0, ambiguity=0.05))


def test_single_tag_must_agree_with_odometry_but_multi_tag_need_not() -> None:
    vision, _ = make_vision()  # odometry at (3, 4)
    assert not vision.add_estimate(estimate(x=5.0, tags=(31,), ambiguity=0.05))
    assert vision.add_estimate(estimate(x=3.5, tags=(31,), ambiguity=0.05))
    assert vision.add_estimate(estimate(x=8.0, tags=(31, 32)))


def sim(*obstacles: ConvexPolygon) -> VisionSim:
    boundary = ConvexPolygon.from_points(
        "boundary",  # WPILib 2027's field frame: the origin at the middle, +x toward the blue wall
        [(-8.2705, -4.0345), (8.2705, -4.0345), (8.2705, 4.0345), (-8.2705, 4.0345)],
    )
    vision, _ = make_vision()
    return VisionSim(vision, CAMERAS, FieldGeometry("test", boundary, obstacles))


def visible(vision_sim: VisionSim, x: float, y: float, heading_deg: float) -> set[int]:
    robot = Pose3d(Pose2d(x, y, Rotation2d.from_degrees(heading_deg)))
    return {
        tag.id
        for camera in vision_sim._cameras
        for tag in vision_sim._visible_tags(camera, robot)
    }


def test_blue_wall_tags_visible_when_facing_them() -> None:
    assert {31, 32} <= visible(sim(), 5.2705, 0.2845, 0.0)


def test_nothing_visible_when_facing_away() -> None:
    assert not {29, 30, 31, 32} & visible(sim(), 5.2705, 0.2845, 180.0)


def test_obstacle_blocks_line_of_sight() -> None:
    wall = ConvexPolygon.rectangle("wall", (6.7705, 0.1345), (0.2, 2.0))
    assert not {31, 32} & visible(sim(wall), 5.2705, 0.2845, 0.0)
