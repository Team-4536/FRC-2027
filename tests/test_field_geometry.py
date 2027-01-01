"""Tests for the simple 2D field geometry shared by odometry and the drivetrain sim."""

import json
from pathlib import Path
from math import asin, atan, hypot, isclose, pi, radians, sqrt, tan

import pytest
from wpimath import Pose2d, Rotation2d, Translation3d

from telem.fieldGeometry import DEFAULT_FIELD, ConvexPolygon, FieldGeometry, Point, Surface
from utils.constants import ROBOT_HEIGHT
from utils.units import meters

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
    # WPILib 2027's field frame: the origin at the middle
    assert field.boundary.project((1.0, 0.0)) == (-8.2705, 8.2705)


def test_tiny_overlap_is_resolved_but_not_reported() -> None:
    pose, contacts = resolve(square_field(), HALF - 0.0005, 2.0)
    assert isclose(pose.x, HALF)
    assert contacts == []
    # Unless asked to report every push (the drivetrain sim's probe just beyond the bumpers)
    _, contacts = square_field().resolve(Pose2d(HALF - 0.0005, 2.0, Rotation2d()), SIZE, SIZE, contact_tolerance=0.0)
    assert contacts == ["boundary"]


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


def test_load_version_3_leaves_out_what_stops_only_pieces(tmp_path: Path) -> None:
    path = tmp_path / "field.json"
    path.write_text(
        json.dumps({
            "version": 3,
            "boundary": [[0, 0], [10, 0], [10, 5], [0, 5]],
            "obstacles": [
                {"name": "hub", "polygon": [[4, 2], [5, 2], [5, 3], [4, 3]]},
                {"name": "depot rim", "polygon": [[0, 1], [0.7, 1], [0.7, 1.05], [0, 1.05]], "z": [0, 0.029], "stops": "pieces"},
                {"name": "railing", "polygon": [[9, 0], [9.1, 0], [9.1, 5], [9, 5]], "stops": "robots"},
            ],
            "surfaces": [
                {"name": "ramp", "polygon": [[2, 1, 0], [4, 1, 0.2], [4, 4, 0.2], [2, 4, 0]]},
                {"name": "chute", "polygon": [[6, 1, 0.7], [7, 1, 0.45], [7, 2, 0.45], [6, 2, 0.7]], "stops": "pieces"},
            ],
            "hulls": [{"name": "funnel", "vertices": [[4, 2, 1.2], [5, 2, 1.2], [4.5, 3, 1.8]], "stops": "pieces"}],
            "goals": [],
            "openings": [],
        })
    )
    field = FieldGeometry.load(path)
    assert [o.name for o in field.obstacles] == ["hub", "railing"]
    assert [s.name for s in field.surfaces] == ["ramp"]
    assert field.floor_height((6.5, 1.5)) == 0, "a robot doesn't ride the chute"


def test_newer_version_is_refused(tmp_path: Path) -> None:
    path = tmp_path / "field.json"
    path.write_text(json.dumps({"version": 4, "boundary": [[0, 0], [1, 0], [1, 1]]}))
    with pytest.raises(ValueError, match="newer"):
        FieldGeometry.load(path)


# The 2026 field, exported by Model Primer from FIRST's field model

REBUILT = FieldGeometry.load(Path(__file__).parent.parent / "src/telem/fieldLayouts/rebuilt2026.json")
CENTER = (0.0, 0.0)  # WPILib 2027's field frame
# How far twins' points may differ: they're measured on each alliance's own parts
TWIN_TOLERANCE: meters = 0.003


def test_rebuilt_alliances_are_twins() -> None:
    """Red is blue turned 180° about the field's middle, except the trench arms: the field has each trench's hinged
    arm on the same side (low y in WPILib 2027's frame), so those are mirrored end for end, and a mirrored right is that alliance's left.
    Pieces of one thing share a name, so twins are compared by name, all their pieces together."""

    def shapes(prefix: str) -> dict[str, list[ConvexPolygon]]:
        named: dict[str, list[ConvexPolygon]] = {}
        for obstacle in REBUILT.obstacles:
            if obstacle.name.startswith(prefix):
                named.setdefault(obstacle.name.removeprefix(prefix), []).append(obstacle)
        return named

    def matches(a: list[Point], b: list[Point]) -> bool:
        return len(a) == len(b) and all(
            any(hypot(x - u, y - v) <= TWIN_TOLERANCE for u, v in b) for x, y in a
        )

    blue, red = shapes("Blue "), shapes("Red ")
    assert sorted(blue) == sorted(red)
    for name, pieces in blue.items():
        if name.startswith("Trench arm"):
            other = name.replace("right", "?").replace("left", "right").replace("?", "left")
            moved = [[(2 * CENTER[0] - x, y) for x, y in o.points] for o in pieces]
        else:
            other = name
            moved = [[(2 * CENTER[0] - x, 2 * CENTER[1] - y) for x, y in o.points] for o in pieces]
        twins = red[other]
        assert len(twins) == len(pieces), name
        assert matches([p for piece in moved for p in piece], [p for t in twins for p in t.points]), name
        assert sorted((o.bottom, o.top) for o in pieces) == sorted((o.bottom, o.top) for o in twins), name
    for surface in REBUILT.surfaces:
        if surface.name.startswith("Blue"):
            x, y = surface.outline.centroid()
            assert isclose(
                REBUILT.floor_height((2 * CENTER[0] - x, 2 * CENTER[1] - y)),
                REBUILT.floor_height((x, y)),
                abs_tol=TWIN_TOLERANCE,
            )


def test_rebuilt_trench_fits_a_low_robot_only() -> None:
    under_trench = Pose2d(3.6455, 3.4345, Rotation2d.from_degrees(180))
    pose, contacts = REBUILT.resolve(under_trench, SIZE, SIZE, ROBOT_HEIGHT)
    assert (pose.x, pose.y, contacts) == (under_trench.x, under_trench.y, [])
    _, contacts = REBUILT.resolve(under_trench, SIZE, SIZE, 0.8)
    assert contacts == ["Blue Trench arm, right"]


def test_rebuilt_bump_tilts_the_robot() -> None:
    # Driving from the blue wall toward the middle (-x), up the bump's slope
    climbing = REBUILT.terrain(Pose2d(3.9205, 1.5345, Rotation2d.from_degrees(180)), WHEELS)
    assert climbing.rotation().y < -radians(10)  # the bump's slopes are about 15°
    assert REBUILT.surfaces_under([(3.9205, 1.5345)]) == ["Blue Bump, right"]
    top = REBUILT.terrain(Pose2d(3.6445, 1.5345, Rotation2d.from_degrees(180)), WHEELS)
    # Straddling the ridge (0.167 m up, 15° slopes), one wheel pair on each slope: level within a few hundredths of
    # a degree (the ridge is measured, not exactly here), at the wheels' height. The frame isn't checked against
    # the ridge, so a robot can't get stuck on top.
    assert isclose(top.rotation().y, 0.0, abs_tol=radians(0.1))
    assert isclose(top.z, 0.167 - 0.3 * tan(radians(15)), abs_tol=2e-3)
