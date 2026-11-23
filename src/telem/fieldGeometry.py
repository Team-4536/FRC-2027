"""Simple 2D field geometry: the walls and obstacles, and keeping a robot outside them.

Shared by the robot code (odometry won't believe the robot is inside a wall) and the drivetrain sim (the
simulated robot can't drive through one).

A field file (JSON, meters, WPILib field coordinates) has a convex `boundary` the robot must stay inside and
convex `obstacles` it must stay out of. Obstacles are either `{"name", "polygon": [[x, y], ...]}` or
`{"name", "rect": {"center": [x, y], "size": [length, width], "rotation_deg": 0}}`.

The robot is its bumper rectangle. `resolve` pushes it out of anything it overlaps (translation only, using
the separating axis theorem).
"""

import json
from dataclasses import dataclass
from math import cos, hypot, radians, sin
from pathlib import Path

from wpimath import Pose2d, Translation2d

from utils.units import meters

type Point = tuple[float, float]

# Resolving one overlap can push into another (e.g. a corner between two walls), so repeat a few times
MAX_RESOLVE_PASSES = 4
MIN_POLYGON_POINTS = 3
# Overlaps this small are still resolved but not reported, so a robot sliding along a wall with a tiny
# heading error doesn't flicker in and out of contact
CONTACT_TOLERANCE: meters = 0.001
DEFAULT_FIELD = Path(__file__).parent / "fieldLayouts" / "perimeter2026.json"


def _dot(a: Point, b: Point) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


@dataclass(frozen=True)
class ConvexPolygon:
    """A convex polygon with its points stored counterclockwise."""

    name: str
    points: tuple[Point, ...]

    @classmethod
    def from_points(cls, name: str, points: list[Point]) -> ConvexPolygon:
        if len(points) < MIN_POLYGON_POINTS:
            message = f"{name}: a polygon needs at least {MIN_POLYGON_POINTS} points"
            raise ValueError(message)
        signed_area = sum(
            _cross((0.0, 0.0), points[i], points[(i + 1) % len(points)])
            for i in range(len(points))
        )
        if signed_area < 0:
            points = list(points)
            points.reverse()
        n = len(points)
        if any(
            _cross(points[i], points[(i + 1) % n], points[(i + 2) % n]) < 0
            for i in range(n)
        ):
            message = f"{name}: polygon is not convex; split it into convex pieces"
            raise ValueError(message)
        return cls(name, tuple((float(x), float(y)) for x, y in points))

    @classmethod
    def rectangle(
        cls, name: str, center: Point, size: Point, rotation_rad: float = 0.0
    ) -> ConvexPolygon:
        hx, hy = size[0] / 2.0, size[1] / 2.0
        c, s = cos(rotation_rad), sin(rotation_rad)
        corners = [(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)]
        return cls(
            name,
            tuple(
                (center[0] + x * c - y * s, center[1] + x * s + y * c)
                for x, y in corners
            ),
        )

    def edges(self) -> list[tuple[Point, Point]]:
        n = len(self.points)
        return [(self.points[i], self.points[(i + 1) % n]) for i in range(n)]

    def inward_normals(self) -> list[tuple[Point, Point]]:
        """(point on edge, unit normal pointing into the polygon) for each edge."""
        normals = []
        for a, b in self.edges():
            ex, ey = b[0] - a[0], b[1] - a[1]
            length = hypot(ex, ey)
            normals.append((a, (-ey / length, ex / length)))
        return normals

    def project(self, axis: Point) -> tuple[float, float]:
        values = [_dot(p, axis) for p in self.points]
        return min(values), max(values)

    def centroid(self) -> Point:
        n = len(self.points)
        return (
            sum(p[0] for p in self.points) / n,
            sum(p[1] for p in self.points) / n,
        )


def _push_out_of(robot: ConvexPolygon, obstacle: ConvexPolygon) -> Point | None:
    """Smallest translation that separates `robot` from `obstacle`, or None if they don't overlap."""
    best_depth = float("inf")
    best_axis: Point = (0.0, 0.0)
    for polygon in (robot, obstacle):
        for _, axis in polygon.inward_normals():
            r_min, r_max = robot.project(axis)
            o_min, o_max = obstacle.project(axis)
            depth = min(r_max - o_min, o_max - r_min)
            if depth <= 0.0:
                return None
            if depth < best_depth:
                best_depth, best_axis = depth, axis

    # Point the push from the obstacle toward the robot
    rc, oc = robot.centroid(), obstacle.centroid()
    if _dot((rc[0] - oc[0], rc[1] - oc[1]), best_axis) < 0:
        best_axis = (-best_axis[0], -best_axis[1])
    return best_axis[0] * best_depth, best_axis[1] * best_depth


def _push_inside(robot: ConvexPolygon, boundary: ConvexPolygon) -> Point | None:
    """Translation that brings every robot corner back inside the boundary, or None if already inside."""
    dx = dy = 0.0
    for point, normal in boundary.inward_normals():
        depth = max(
            -_dot((c[0] - point[0], c[1] - point[1]), normal) for c in robot.points
        )
        if depth > 0.0:
            dx += normal[0] * depth
            dy += normal[1] * depth
    if dx == 0.0 and dy == 0.0:
        return None
    return dx, dy


@dataclass(frozen=True)
class FieldGeometry:
    name: str
    boundary: ConvexPolygon
    obstacles: tuple[ConvexPolygon, ...]

    @classmethod
    def load(cls, path: Path = DEFAULT_FIELD) -> FieldGeometry:
        data = json.loads(path.read_text())
        obstacles = []
        for entry in data.get("obstacles", []):
            name = entry["name"]
            if "polygon" in entry:
                obstacles.append(
                    ConvexPolygon.from_points(
                        name, [tuple(p) for p in entry["polygon"]]
                    )
                )
            else:
                rect = entry["rect"]
                obstacles.append(
                    ConvexPolygon.rectangle(
                        name,
                        tuple(rect["center"]),
                        tuple(rect["size"]),
                        radians(rect.get("rotation_deg", 0.0)),
                    )
                )
        boundary = ConvexPolygon.from_points(
            "boundary", [tuple(p) for p in data["boundary"]]
        )
        return cls(data.get("name", path.stem), boundary, tuple(obstacles))

    def resolve(
        self, pose: Pose2d, length: meters, width: meters
    ) -> tuple[Pose2d, list[str]]:
        """Move a robot with the given bumper size out of anything it overlaps.

        :return: The corrected pose and the names of what the robot is touching.
        """
        contacts: list[str] = []
        for _ in range(MAX_RESOLVE_PASSES):
            robot = ConvexPolygon.rectangle(
                "robot", (pose.x, pose.y), (length, width), pose.rotation().radians()
            )
            pushes = [("boundary", _push_inside(robot, self.boundary))]
            pushes += [(o.name, _push_out_of(robot, o)) for o in self.obstacles]
            hits = [(name, push) for name, push in pushes if push is not None]
            if not hits:
                break
            # Apply the deepest push first; others are rechecked on the next pass
            name, (dx, dy) = max(hits, key=lambda hit: hypot(*hit[1]))
            pose = Pose2d(pose.translation() + Translation2d(dx, dy), pose.rotation())
            if hypot(dx, dy) > CONTACT_TOLERANCE and name not in contacts:
                contacts.append(name)
        return pose, contacts
