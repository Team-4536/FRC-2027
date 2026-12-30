"""Tests for running in either field frame (utils/fieldFrame.py): the 2026 values are the field files' and tag
layout's from before they were converted to the 2027 frame."""

from math import pi
from pathlib import Path

import pytest
from wpimath import Pose2d, Rotation2d, Translation2d

from telem.fieldGeometry import FieldGeometry, read_field_file
from telem.vision import load_tag_layout
from utils import fieldFrame
from utils.constants import (
    BUMPER_LENGTH,
    BUMPER_WIDTH,
    FIELD_LENGTH,
    FIELD_WIDTH,
    ROBOT_HEIGHT,
)
from utils.fieldFrame import FieldFrame

PERIMETER = Path(__file__).parent.parent / "src/telem/fieldLayouts/perimeter2026.json"


@pytest.fixture
def frame_2026(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(fieldFrame, "FIELD_FRAME", FieldFrame.WPILIB_2026)


def close(a: list[float], b: list[float], tolerance: float = 1e-6) -> bool:
    return len(a) == len(b) and all(
        abs(x - y) < tolerance for x, y in zip(a, b, strict=True)
    )


def test_the_2027_frame_leaves_field_data_alone() -> None:
    data = read_field_file()
    assert data["frame"] == "center"
    assert close(data["boundary"][0], [8.2705, 4.0345])
    pose = Pose2d(1.0, 2.0, Rotation2d(0.5))
    assert fieldFrame.from_2027(pose) == pose


@pytest.mark.usefixtures("frame_2026")
def test_the_field_file_in_the_2026_frame() -> None:
    data = read_field_file()
    assert data["frame"] == "blue corner"
    assert all(
        close(a, b)
        for a, b in zip(
            data["boundary"],
            [[0.0, 0.0], [16.541, 0.0], [16.541, 8.069], [0.0, 8.069]],
            strict=True,
        )
    )
    outpost = data["obstacles"][0]
    assert outpost["name"] == "Blue Outpost, right"
    assert close(outpost["polygon"][0], [0.0, 0.26])
    assert outpost["z"] == [0.419, 1.228]  # heights aren't coordinates on the floor


@pytest.mark.usefixtures("frame_2026")
def test_points_angles_and_heights_turn_with_the_field() -> None:
    data = fieldFrame.field_file(
        {
            "obstacles": [
                {
                    "name": "box",
                    "rect": {
                        "center": [1.0, 2.0],
                        "size": [0.5, 0.3],
                        "rotation_deg": 30.0,
                    },
                }
            ],
            "surfaces": [{"name": "ramp", "polygon": [[0.0, 0.0, 0.2]]}],
            "goals": [
                {
                    "name": "hub",
                    "polygon": [[0.0, 0.0]],
                    "exits": [{"position": [1.0, 1.0], "heading": 90.0}],
                }
            ],
        }
    )
    rect = data["obstacles"][0]["rect"]
    assert close(rect["center"], [FIELD_LENGTH / 2 - 1.0, FIELD_WIDTH / 2 - 2.0])
    assert rect["size"] == [0.5, 0.3]
    assert rect["rotation_deg"] == -150.0
    assert close(
        data["surfaces"][0]["polygon"][0], [FIELD_LENGTH / 2, FIELD_WIDTH / 2, 0.2]
    )
    exit_ = data["goals"][0]["exits"][0]
    assert close(exit_["position"], [FIELD_LENGTH / 2 - 1.0, FIELD_WIDTH / 2 - 1.0])
    assert exit_["heading"] == -90.0


@pytest.mark.usefixtures("frame_2026")
def test_tags_in_the_2026_frame() -> None:
    tag = load_tag_layout()[31]
    assert abs(tag.x - 0.0080772) < 1e-6
    assert abs(tag.y - 3.7457126) < 1e-6
    assert abs(tag.z - 0.55245) < 1e-6
    assert abs(tag.rotation().z) < 1e-6  # facing +x, out of the blue wall


@pytest.mark.usefixtures("frame_2026")
def test_poses_in_the_2026_frame() -> None:
    # The blue wall's right corner, facing downfield, is Pose2d() in the 2026 frame
    corner = fieldFrame.from_2027(
        Pose2d(FIELD_LENGTH / 2, FIELD_WIDTH / 2, Rotation2d(pi))
    )
    assert abs(corner.x) < 1e-9 and abs(corner.y) < 1e-9
    assert abs(corner.rotation().radians()) < 1e-9
    assert fieldFrame.from_2027(Translation2d(0.0, 0.0)) == Translation2d(
        FIELD_LENGTH / 2, FIELD_WIDTH / 2
    )


def test_driver_forward_is_toward_the_other_alliance(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # 2027: +x toward the blue wall
    assert abs(fieldFrame.driver_forward(is_red=False).degrees()) == pytest.approx(
        180.0
    )
    assert fieldFrame.driver_forward(is_red=True).degrees() == pytest.approx(0.0)
    monkeypatch.setattr(fieldFrame, "FIELD_FRAME", FieldFrame.WPILIB_2026)
    # 2026: +x toward the red wall
    assert fieldFrame.driver_forward(is_red=False).degrees() == pytest.approx(0.0)
    assert abs(fieldFrame.driver_forward(is_red=True).degrees()) == pytest.approx(180.0)


def test_field_bounds(monkeypatch: pytest.MonkeyPatch) -> None:
    assert fieldFrame.field_bounds() == (
        -FIELD_LENGTH / 2,
        FIELD_LENGTH / 2,
        -FIELD_WIDTH / 2,
        FIELD_WIDTH / 2,
    )
    monkeypatch.setattr(fieldFrame, "FIELD_FRAME", FieldFrame.WPILIB_2026)
    assert fieldFrame.field_bounds() == (0.0, FIELD_LENGTH, 0.0, FIELD_WIDTH)


@pytest.mark.usefixtures("frame_2026")
def test_walls_in_the_2026_frame() -> None:
    field = FieldGeometry.load(PERIMETER)
    # Pushed back out of the blue wall, which is at x = 0 in the 2026 frame
    inside, contacts = field.resolve(
        Pose2d(0.1, 4.0, Rotation2d()), BUMPER_LENGTH, BUMPER_WIDTH, ROBOT_HEIGHT
    )
    assert abs(inside.x - BUMPER_LENGTH / 2) < 1e-6
    assert contacts
