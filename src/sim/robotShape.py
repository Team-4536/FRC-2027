"""The simulated robot's shape for collisions: its bumpers, and the intake reaching out past them when deployed.

Measured on dino-juice-onshape (the 2026 robot's model, prepared in Model Primer, 2026-11-25), in robot coordinates
(x forward, y left, z up from the floor). The intake is a four-bar: its arms turn on a shaft in the frame, and the
rollers' assembly (rollers, mounts, and bar) swings level on the arms' ends. It doesn't turn, so it stays one box,
carried on the arc its pin makes about the upper arms' pivot. Its angle is Model Primer's "Intake" mechanism: 0 as
modeled (deployed, reaching over the bumpers), -π/2 stowed upright inside the frame; positive goes toward the floor.
"""

from math import cos, sin

from telem.fieldGeometry import RobotPart
from utils.constants import BUMPER_LENGTH, BUMPER_WIDTH, ROBOT_HEIGHT
from utils.units import meters, radians

INTAKE_STOWED: radians = -1.57079633
INTAKE_DEPLOYED: radians = 0.0

# The rollers' assembly as modeled (deployed): forward, left, and up ranges
_ROLLERS_FORWARD: tuple[meters, meters] = (0.4029, 0.6521)
_ROLLERS_HALF_WIDTH: meters = 0.3429
_ROLLERS_UP: tuple[meters, meters] = (0.0127, 0.3318)
# The upper arms' pivot in the frame, and the pin on their ends that carries the rollers: (forward, up)
_PIVOT: tuple[meters, meters] = (0.1778, 0.1995)
_PIN: tuple[meters, meters] = (0.4632, 0.3064)


def bumpers() -> RobotPart:
    return RobotPart("bumpers", (0.0, 0.0), (BUMPER_LENGTH, BUMPER_WIDTH), 0.0, ROBOT_HEIGHT)


def intake(angle: radians) -> RobotPart:
    """The intake's rollers at an angle (clamped to stowed…deployed)."""
    angle = max(INTAKE_STOWED, min(INTAKE_DEPLOYED, angle))
    # Turning toward stowed (negative) lifts the pin forward-to-up: counterclockwise in the forward-up plane
    turn = -angle
    arm = (_PIN[0] - _PIVOT[0], _PIN[1] - _PIVOT[1])
    c, s = cos(turn), sin(turn)
    dx = arm[0] * c - arm[1] * s - arm[0]
    dz = arm[0] * s + arm[1] * c - arm[1]
    back, front = (_ROLLERS_FORWARD[0] + dx, _ROLLERS_FORWARD[1] + dx)
    bottom, top = (_ROLLERS_UP[0] + dz, _ROLLERS_UP[1] + dz)
    return RobotPart(
        "intake",
        ((back + front) / 2.0, 0.0),
        (front - back, 2.0 * _ROLLERS_HALF_WIDTH),
        bottom,
        top,
    )


def robot_parts(intake_angle: radians) -> list[RobotPart]:
    return [bumpers(), intake(intake_angle)]
