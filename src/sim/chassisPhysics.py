"""The simulated chassis: the state and interface the two physics share, and the robot's mass.

`sim/flatPhysics.py` and `sim/mujocoPhysics.py` each move the chassis their own way. In both, the wheels
(`sim/swerveDriveSim.py`) push it.
"""

from abc import ABC, abstractmethod
from collections.abc import Sequence
from math import cos, sin

from wpimath import Pose2d, Pose3d, Rotation2d

from sim.swerveDriveSim import SwerveDriveSim
from telem.fieldGeometry import FieldGeometry, RobotPart
from utils.constants import MODULE_DISTANCE
from utils.units import (
    kilogram_square_meters,
    kilograms,
    meters,
    meters_per_second,
    radians,
    radians_per_second,
    seconds,
)

# TODO: Placeholder physical constants until the 2027 robot exists
ROBOT_MASS: kilograms = 55.0  # robot + battery + bumpers
FRAME_SIZE: meters = 2 * MODULE_DISTANCE + 0.14  # square frame around the modules
# Treating the robot as a uniform square plate
ROBOT_MOI: kilogram_square_meters = ROBOT_MASS * (2 * FRAME_SIZE**2) / 12
GRAVITY = 9.81


class ChassisPhysics(ABC):
    """Where the chassis is and how it's moving, in field coordinates."""

    def __init__(self, drive: SwerveDriveSim, geometry: FieldGeometry, start: Pose2d) -> None:
        self._drive = drive
        self._geometry = geometry
        self.x: meters = start.x
        self.y: meters = start.y
        self.heading: radians = start.rotation().radians()
        self.vx: meters_per_second = 0.0
        self.vy: meters_per_second = 0.0
        self.omega: radians_per_second = 0.0
        self.pose3d = Pose3d()  # with height and tilt
        self.contacts: list[str] = []  # the field elements it's touching
        self.surfaces: list[str] = []  # the ramps under its wheels

    @property
    def pose(self) -> Pose2d:
        return Pose2d(self.x, self.y, Rotation2d(self.heading))

    @abstractmethod
    def update(self, dt: seconds, parts: Sequence[RobotPart], on_blocks: bool) -> None:
        """Move the chassis by one robot loop. `parts` is the shape it collides with now."""

    @abstractmethod
    def teleport(self, pose: Pose2d) -> None:
        """Put the chassis somewhere else, stopped."""

    def stop(self) -> None:
        self.vx = self.vy = self.omega = 0.0

    def publish(self) -> None:  # noqa: B027 (optional: the flat physics has nothing of its own)
        """Publish what only this physics has."""

    def _push_from_wheels(self, dt: seconds) -> None:
        """Run the wheels for a slice and add the momentum they give the chassis to its velocity."""
        force_x, force_y, torque = self._drive.step(dt, self.heading, self.vx, self.vy, self.omega)
        self.vx += force_x / ROBOT_MASS * dt
        self.vy += force_y / ROBOT_MASS * dt
        self.omega += torque / ROBOT_MOI * dt

    def _find_surfaces(self) -> list[str]:
        c, s = cos(self.heading), sin(self.heading)
        return self._geometry.surfaces_under(
            [(self.x + u * c - v * s, self.y + u * s + v * c) for u, v in self._drive.wheel_locations]
        )
