"""The flat (2.5D) physics: the chassis is a rigid body moved here, kept on the field with `telem/fieldGeometry.py`.

- Walls and field elements stop motion into them, so the wheels stall or spin in place, as on a real robot. Overhead
  elements the robot fits under don't.
- Ramps tilt the chassis: its height, pitch, and roll come from the floor under the wheels. Driving is otherwise
  unchanged (no gravity along the slope yet).
"""

from collections.abc import Sequence
from math import hypot

from wpimath import Pose2d

from sim.chassisPhysics import ChassisPhysics
from sim.swerveDriveSim import SUBSTEP, SwerveDriveSim
from telem.fieldGeometry import FieldGeometry, RobotPart
from utils.units import meters, seconds

# How often walls are checked. While touching a wall, motion into it is also blocked on every physics step,
# found by checking with bumpers this much bigger.
COLLISION_STEP: seconds = 0.005
CONTACT_MARGIN: meters = 0.002


class FlatPhysics(ChassisPhysics):
    """The chassis integrated here, collisions resolved against the field file."""

    def __init__(
        self,
        drive: SwerveDriveSim,
        geometry: FieldGeometry,
        start: Pose2d,
        parts: Sequence[RobotPart],
    ) -> None:
        super().__init__(drive, geometry, start)
        self._parts = parts
        self._wall_normal: tuple[float, float] | None = None
        self._collide()
        self._update_terrain()

    def update(self, dt: seconds, parts: Sequence[RobotPart], on_blocks: bool) -> None:
        self._parts = parts
        steps = max(1, round(dt / SUBSTEP))
        step_dt = dt / steps
        steps_per_collision = max(1, round(COLLISION_STEP / step_dt))
        contacts: set[str] = set()
        for step in range(1, steps + 1):
            if on_blocks:
                self._drive.step_in_air(step_dt)
                continue
            self._step(step_dt)
            if step % steps_per_collision == 0 or step == steps:
                contacts.update(self._collide())
        self.contacts = sorted(contacts)
        self._update_terrain()

    def teleport(self, pose: Pose2d) -> None:
        self.x, self.y = pose.x, pose.y
        self.heading = pose.rotation().radians()
        self.stop()
        self.contacts = self._collide()
        self._update_terrain()

    def stop(self) -> None:
        super().stop()
        self._wall_normal = None

    def _step(self, dt: seconds) -> None:
        self._push_from_wheels(dt)
        self._block_motion_into_wall()
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.heading += self.omega * dt

    def _collide(self) -> list[str]:
        """Push the chassis out of walls and obstacles, stop its motion into them, and note which way any wall
        it's touching faces."""
        before = self.pose
        after, contacts = self._geometry.resolve_parts(before, self._parts)
        self.x, self.y = after.x, after.y
        self._wall_normal = self._push_direction(before, after)
        self._block_motion_into_wall()

        # A robot resting against a wall isn't overlapping it, so look for walls just beyond the bumpers. That
        # decides both what it's touching and which motion to block until the next check. Any overlap counts: a
        # robot blocked within the margin (it can rest up to the margin away) is touching.
        margin = 2 * CONTACT_MARGIN
        probe, touching = self._geometry.resolve_parts(
            after,
            [part.grown(margin) for part in self._parts],
            contact_tolerance=0.0,
        )
        self._wall_normal = self._push_direction(after, probe)
        return sorted(set(contacts) | set(touching))

    def _update_terrain(self) -> None:
        """Stand the chassis on the floor under its wheels."""
        self.pose3d = self._geometry.terrain(self.pose, self._drive.wheel_locations)
        self.surfaces = self._find_surfaces()

    @staticmethod
    def _push_direction(before: Pose2d, after: Pose2d) -> tuple[float, float] | None:
        push_x, push_y = after.x - before.x, after.y - before.y
        push = hypot(push_x, push_y)
        return (push_x / push, push_y / push) if push > 0.0 else None

    def _block_motion_into_wall(self) -> None:
        """Walls don't bounce: lose the velocity into a wall the robot is touching."""
        if self._wall_normal is None:
            return
        nx, ny = self._wall_normal
        into = self.vx * nx + self.vy * ny
        if into < 0.0:
            self.vx -= into * nx
            self.vy -= into * ny
