"""Tests for the simple 2D field collision used by the drivetrain sim."""

import json
from pathlib import Path
from math import isclose, pi, sqrt

import pytest
from wpimath import Pose2d, Rotation2d

from sim.fieldCollision import DEFAULT_FIELD, ConvexPolygon, FieldGeometry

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
        json.dumps(
            {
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
            }
        )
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
