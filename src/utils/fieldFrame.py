"""Which field frame the robot code works in, and turning field data into it.

WPILib 2027 moved the field origin: its frame has the origin at the field's middle with +x toward the blue alliance
wall; 2026's had it at the blue wall's right corner (as the blue drivers see it) with +x toward the red wall. The
two are turned 180° from each other about the field's middle. `FIELD_FRAME` picks one for everything: odometry,
vision, driving, and the simulation.

The field files in `telem/fieldLayouts/` are in the 2027 frame. Everything that reads them or names a spot on the
field goes through `from_2027` (poses), `field_file` (a field file's JSON) or `tag_pose` (AprilTags), so it works
in either frame. The field file the simulation publishes says which frame it's in (`"frame"`, `FieldFrame.value`),
so a viewer (SimBot) can draw either.
"""

from enum import Enum
from math import pi
from typing import Any, cast

from wpimath import Pose2d, Pose3d, Rotation2d, Rotation3d, Translation2d, Translation3d

from utils.constants import FIELD_LENGTH, FIELD_WIDTH
from utils.units import meters


class FieldFrame(Enum):
    WPILIB_2027 = "center"  # origin at the field's middle, +x toward the blue wall
    WPILIB_2026 = (
        "blue corner"  # origin at the blue wall's right corner, +x toward the red wall
    )


# The frame the robot code works in
FIELD_FRAME: FieldFrame = FieldFrame.WPILIB_2027

_HALF_TURN = Rotation2d(pi)


def _turned() -> bool:
    return FIELD_FRAME == FieldFrame.WPILIB_2026


def _point(x: meters, y: meters) -> tuple[meters, meters]:
    """A 2027-frame point in `FIELD_FRAME`."""
    if _turned():
        return FIELD_LENGTH / 2 - x, FIELD_WIDTH / 2 - y
    return x, y


def from_2027[T: (Pose2d, Translation2d)](value: T) -> T:
    """A pose or point given in the 2027 frame, in `FIELD_FRAME`."""
    x, y = _point(value.x, value.y)
    if isinstance(value, Pose2d):
        rotation = value.rotation() + _HALF_TURN if _turned() else value.rotation()
        return Pose2d(x, y, rotation)
    return Translation2d(x, y)


def tag_pose(pose: Pose3d) -> Pose3d:
    """An AprilTag's pose from a 2027-frame layout, in `FIELD_FRAME`."""
    if not _turned():
        return pose
    x, y = _point(pose.x, pose.y)
    return Pose3d(
        Translation3d(x, y, pose.z), pose.rotation().rotate_by(Rotation3d(0.0, 0.0, pi))
    )


def driver_forward(is_red: bool) -> Rotation2d:
    """The field direction away from an alliance's driver station: toward the other alliance's wall."""
    toward_red = Rotation2d() if _turned() else _HALF_TURN
    return toward_red + _HALF_TURN if is_red else toward_red


def field_bounds() -> tuple[meters, meters, meters, meters]:
    """The field's carpet (inside the walls) as x min, x max, y min, y max."""
    if _turned():
        return 0.0, FIELD_LENGTH, 0.0, FIELD_WIDTH
    return -FIELD_LENGTH / 2, FIELD_LENGTH / 2, -FIELD_WIDTH / 2, FIELD_WIDTH / 2


# Field file keys holding points (a list of them, or one), and angles in degrees
_POINT_LISTS = ("boundary", "polygon", "vertices", "points")
_POINTS = ("center", "position")
_ANGLES = ("rotation_deg", "heading")


def field_file(data: dict[str, Any]) -> dict[str, Any]:
    """A field file's JSON (SimBot's field file, any version, in the 2027 frame) in `FIELD_FRAME`, marked with it."""
    converted = dict(
        cast("dict[str, Any]", _convert(data))
    )  # a copy: in the 2027 frame it's `data` itself
    converted["frame"] = FIELD_FRAME.value
    if _turned():
        converted["origin"] = (
            "WPILib 2026 field coordinates: blue alliance wall, right corner as seen from the blue driver station"
        )
    return converted


def _convert(value: object) -> object:
    if isinstance(value, list):
        return [_convert(item) for item in value]
    if not isinstance(value, dict) or not _turned():
        return value
    converted = {}
    for key, item in value.items():
        if key in _POINT_LISTS:
            converted[key] = [_convert_point(point) for point in item]
        elif key in _POINTS:
            converted[key] = _convert_point(item)
        elif key in _ANGLES:
            converted[key] = (
                item + 360.0
            ) % 360.0 - 180.0  # turned 180°, kept in [-180, 180)
        else:
            converted[key] = _convert(item)
    return converted


def _convert_point(point: list[float]) -> list[float]:
    x, y = _point(point[0], point[1])
    return [x, y, *point[2:]]
