"""Tests for the simple 2D field geometry shared by odometry and the drivetrain sim."""

import json
from pathlib import Path
from math import asin, atan, isclose, pi, radians, sqrt

import pytest
from wpimath import Pose2d, Rotation2d, Translation3d

from telem.fieldGeometry import DEFAULT_FIELD, ConvexPolygon, FieldGeometry, Point, Surface
from utils.constants import ROBOT_HEIGHT

SIZE = 0.8  # robot bumper length and width
HALF = SIZE / 2


def square_field(*obstacles: ConvexPolygon) -> FieldGeometry:
    boundary = ConvexPolygon.from_points("boundary", [(0, 0), (10, 0), (10, 5), (0, 5)])
    return FieldGeometry("test", boundary, obstacles)


def resolve(
    field: FieldGeometry, x: float, y: float, degrees: float = 0.0
) -> tuple[Pose2d, list[str]]:
    return field.resolve(Pose2d(x, y, Rotation2d.from_degrees(degrees)), SIZE, SIZE)


def test_robot_inside_field_is_untouched() -> None:
    pose, contacts = resolve(square_field(), 5.0, 2.5, 30.0)
    assert (pose.x, pose.y, contacts) == (5.0, 2.5, [])


def test_wall_pushes_robot_back_and_keeps_sliding_motion() -> None:
    pose, contacts = resolve(square_field(), 0.1, 2.0)
    assert isclose(pose.x, HALF)
    assert isclose(pose.y, 2.0)  # motion along the wall is kept
    assert contacts == ["boundary"]


def test_rotated_robot_corner_stops_at_wall() -> None:
    pose, _ = resolve(square_field(), 0.3, 2.5, 45.0)
    assert isclose(pose.x, HALF * sqrt(2))


def test_field_corner_pushes_on_both_axes() -> None:
    pose, _ = resolve(square_field(), 9.9, 4.9)
    assert isclose(pose.x, 10 - HALF) and isclose(pose.y, 5 - HALF)


def test_obstacle_pushes_robot_out_the_nearest_side() -> None:
    block = ConvexPolygon.rectangle("block", (5.0, 2.5), (1.0, 1.0))
    pose, contacts = resolve(square_field(block), 4.2, 2.6)
    assert isclose(pose.x, 4.5 - HALF)
    assert isclose(pose.y, 2.6)
    assert contacts == ["block"]


def test_rotated_obstacle() -> None:
    diamond = ConvexPolygon.rectangle("diamond", (5.0, 2.5), (1.0, 1.0), pi / 4)
    pose, contacts = resolve(square_field(diamond), 4.0, 2.5)
    assert contacts == ["diamond"]
    assert isclose(pose.x, 5.0 - sqrt(0.5) - HALF)


def test_points_may_be_clockwise() -> None:
    clockwise = ConvexPolygon.from_points("cw", [(0, 0), (0, 1), (1, 1), (1, 0)])
    counterclockwise = ConvexPolygon.from_points(
        "ccw", [(0, 0), (1, 0), (1, 1), (0, 1)]
    )
    assert clockwise.inward_normals()[0][1] != (0.0, 0.0)
    assert set(clockwise.points) == set(counterclockwise.points)


def test_concave_polygon_is_rejected() -> None:
    with pytest.raises(ValueError, match="not convex"):
        ConvexPolygon.from_points("L", [(0, 0), (2, 0), (2, 1), (1, 1), (1, 2), (0, 2)])


def test_load_field_file(tmp_path: Path) -> None:
    path = tmp_path / "field.json"
    path.write_text(
        json.dumps({
            "name": "test",
            "boundary": [[0, 0], [10, 0], [10, 5], [0, 5]],
            "obstacles": [
                {"name": "tri", "polygon": [[1, 1], [2, 1], [1.5, 2]]},
                {
                    "name": "box",
                    "rect": {
                        "center": [5, 2.5],
                        "size": [1, 2],
                        "rotation_deg": 90,
                    },
                },
            ],
        })
    )
    field = FieldGeometry.load(path)
    assert [o.name for o in field.obstacles] == ["tri", "box"]
    assert isclose(
        field.obstacles[1].project((1.0, 0.0))[1], 6.0
    )  # rotated: 2 m long in x


def test_default_field_loads() -> None:
    field = FieldGeometry.load(DEFAULT_FIELD)
    assert field.boundary.project((1.0, 0.0)) == (0.0, 16.540)


def test_tiny_overlap_is_resolved_but_not_reported() -> None:
    pose, contacts = resolve(square_field(), HALF - 0.0005, 2.0)
    assert isclose(pose.x, HALF)
    assert contacts == []


# Heights (field file version 2)

RAMP = Surface.from_points("ramp", [(2, 1, 0.0), (4, 1, 0.2), (4, 4, 0.2), (2, 4, 0.0)])
WHEELS = [(0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3)]


def test_low_robot_passes_under_an_overhead_obstacle() -> None:
    arm = ConvexPolygon.rectangle("arm", (5.0, 2.5), (1.0, 1.0), bottom=0.5, top=0.6)
    field = square_field(arm)
    low, contacts = field.resolve(Pose2d(4.8, 2.5, Rotation2d()), SIZE, SIZE, 0.4)
    assert (low.x, contacts) == (4.8, [])
    tall, contacts = field.resolve(Pose2d(4.8, 2.5, Rotation2d()), SIZE, SIZE, 0.8)
    assert isclose(tall.x, 4.5 - HALF)
    assert contacts == ["arm"]


def test_raised_floor_lifts_the_robot_over_a_low_obstacle() -> None:
    curb = ConvexPolygon.rectangle("curb", (5.0, 2.5), (1.0, 1.0), top=0.1)
    deck = Surface.from_points("deck", [(4, 0, 0.15), (6, 0, 0.15), (6, 5, 0.15), (4, 5, 0.15)])
    pose = Pose2d(4.8, 2.5, Rotation2d())
    _, contacts = square_field(curb).resolve(pose, SIZE, SIZE, 0.5)
    assert contacts == ["curb"]
    field = FieldGeometry("test", square_field().boundary, (curb,), (deck,))
    _, contacts = field.resolve(pose, SIZE, SIZE, 0.5)
    assert contacts == []


def test_floor_height_follows_the_surfaces() -> None:
    step = Surface.from_points("step", [(3.5, 1, 0.5), (5, 1, 0.5), (5, 4, 0.5), (3.5, 4, 0.5)])
    field = FieldGeometry("test", square_field().boundary, (), (RAMP, step))
    assert isclose(field.floor_height((3.0, 2.0)), 0.1)
    assert field.floor_height((1.0, 2.0)) == 0.0
    assert field.floor_height((3.8, 2.0)) == 0.5  # the highest surface counts
    assert field.surfaces_under([(3.0, 2.0), (3.8, 2.0), (9.0, 2.0)]) == ["ramp", "step"]


def test_surface_must_be_flat_and_not_vertical() -> None:
    with pytest.raises(ValueError, match="one plane"):
        Surface.from_points("bent", [(0, 0, 0), (1, 0, 0), (1, 1, 0.1), (0, 1, 0)])
    with pytest.raises(ValueError, match="vertical"):
        Surface.from_points("wall", [(0, 0, 0), (1, 0, 0), (1, 0, 1)])


def test_terrain_on_flat_floor() -> None:
    pose = square_field().terrain(Pose2d(5, 2.5, Rotation2d.from_degrees(30)), WHEELS)
    assert (pose.z, pose.rotation().x, pose.rotation().y) == (0.0, 0.0, 0.0)
    assert isclose(pose.rotation().z, radians(30))


def test_terrain_climbing_a_ramp_raises_the_nose() -> None:
    field = FieldGeometry("test", square_field().boundary, (), (RAMP,))
    pose = field.terrain(Pose2d(3, 2.5, Rotation2d()), WHEELS)
    assert isclose(pose.z, 0.1)
    assert isclose(pose.rotation().y, -atan(0.1))  # WPILib: nose up is negative pitch
    assert isclose(pose.rotation().x, 0.0, abs_tol=1e-12)
    nose = Translation3d(1, 0, 0).rotate_by(pose.rotation())
    assert nose.z > 0


def test_terrain_across_a_ramp_rolls() -> None:
    # Facing +y on a ramp that rises toward +x: the right side (+x) is higher, so the left side is down
    field = FieldGeometry("test", square_field().boundary, (), (RAMP,))
    pose = field.terrain(Pose2d(3, 2.5, Rotation2d.from_degrees(90)), WHEELS)
    assert isclose(pose.rotation().x, -asin(0.1 / sqrt(1.01)))
    assert isclose(pose.rotation().y, 0.0, abs_tol=1e-12)
    left = Translation3d(0, 1, 0).rotate_by(pose.rotation())
    assert left.z < 0


def test_load_version_2(tmp_path: Path) -> None:
    path = tmp_path / "field.json"
    path.write_text(
        json.dumps({
            "version": 2,
            "boundary": [[0, 0], [10, 0], [10, 5], [0, 5]],
            "obstacles": [{"name": "arm", "polygon": [[1, 1], [2, 1], [2, 2]], "z": [0.5, 0.6]}],
            "surfaces": [{"name": "ramp", "polygon": [[2, 1, 0], [4, 1, 0.2], [4, 4, 0.2], [2, 4, 0]]}],
        })
    )
    field = FieldGeometry.load(path)
    assert (field.obstacles[0].bottom, field.obstacles[0].top) == (0.5, 0.6)
    assert isclose(field.floor_height((3, 2)), 0.1)


def test_newer_version_is_refused(tmp_path: Path) -> None:
    path = tmp_path / "field.json"
    path.write_text(json.dumps({"version": 3, "boundary": [[0, 0], [1, 0], [1, 1]]}))
    with pytest.raises(ValueError, match="newer"):
        FieldGeometry.load(path)


# The 2026 field

REBUILT = FieldGeometry.load(Path(__file__).parent.parent / "src/telem/fieldLayouts/rebuilt2026.json")
CENTER = (8.270, 4.0345)


def test_rebuilt_is_symmetric_about_the_center_point() -> None:
    def turned(points: tuple[Point, ...]) -> set[tuple[float, float]]:
        return {(round(2 * CENTER[0] - x, 3), round(2 * CENTER[1] - y, 3)) for x, y in points}

    def rounded(points: tuple[Point, ...]) -> set[tuple[float, float]]:
        return {(round(x, 3), round(y, 3)) for x, y in points}

    red = {o.name: o for o in REBUILT.obstacles if o.name.startswith("Red")}
    blue = [o for o in REBUILT.obstacles if o.name.startswith("Blue")]
    assert len(blue) == len(red) == len(REBUILT.obstacles) / 2
    for obstacle in blue:
        twin = red[obstacle.name.replace("Blue", "Red", 1)]
        assert rounded(twin.points) == turned(obstacle.points)
        assert (twin.bottom, twin.top) == (obstacle.bottom, obstacle.top)
    for surface in REBUILT.surfaces:
        if surface.name.startswith("Blue"):
            x, y = surface.outline.centroid()
            assert isclose(
                REBUILT.floor_height((2 * CENTER[0] - x, 2 * CENTER[1] - y)),
                REBUILT.floor_height((x, y)),
            )


def test_rebuilt_trench_fits_a_low_robot_only() -> None:
    under_trench = Pose2d(4.625, 0.6, Rotation2d())
    pose, contacts = REBUILT.resolve(under_trench, SIZE, SIZE, ROBOT_HEIGHT)
    assert (pose.x, pose.y, contacts) == (under_trench.x, under_trench.y, [])
    _, contacts = REBUILT.resolve(under_trench, SIZE, SIZE, 0.8)
    assert contacts == ["Blue Trench arm, right"]


def test_rebuilt_bump_tilts_the_robot() -> None:
    climbing = REBUILT.terrain(Pose2d(4.35, 2.5, Rotation2d()), WHEELS)
    assert climbing.rotation().y < -radians(10)  # the bump's slopes are about 15°
    assert REBUILT.surfaces_under([(4.35, 2.5)]) == ["Blue Bump, right"]
    top = REBUILT.terrain(Pose2d(4.625, 2.5, Rotation2d()), WHEELS)
    # Straddling the ridge, one wheel pair on each slope: level, at the wheels' height (the frame isn't checked
    # against the ridge, so a robot can't get stuck on top)
    assert isclose(top.rotation().y, 0.0, abs_tol=1e-9)
    assert isclose(top.z, 0.165 - 0.3 * 0.150 / 0.564, abs_tol=1e-3)
