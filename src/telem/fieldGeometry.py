"""Simple field geometry: the walls, obstacles, and ramps, and keeping a robot outside the walls and obstacles.

Shared by the robot code (odometry won't believe the robot is inside a wall) and the drivetrain sim (the
simulated robot can't drive through one, and tilts going over a ramp).

A field file (JSON, meters, WPILib 2027 field coordinates, turned into `utils.fieldFrame.FIELD_FRAME` as it's
read) has a convex `boundary` the robot must stay inside and convex `obstacles` it must stay out of. Obstacles are either `{"name", "polygon": [[x, y], ...]}` or
`{"name", "rect": {"center": [x, y], "size": [length, width], "rotation_deg": 0}}`.

Version 2 (`"version": 2`) adds heights. Files without a version are version 1, and newer versions are refused.
- An obstacle's optional `"z": [bottom, top]` is the height range it fills; without it, it fills every height. A
  robot only hits an obstacle its own height range overlaps, so it can drive under an overhead one (a trench).
- `surfaces` raise the floor: each is `{"name", "polygon": [[x, y, z], ...]}`, a flat convex patch, tilted or
  not (a ramp is one or more patches sharing a name). Where patches overlap the highest one counts; off every
  patch the floor is at 0.

Version 3 (Model Primer's, for a 3D sim with game pieces) adds what an obstacle or surface stops: `"stops":
"robots"` or `"pieces"`, absent for both. This flat physics has no game pieces, so it leaves out what stops only
pieces (a depot's rim a robot drives over, an outpost's chute). Version 3's `hulls`, `goals` and `openings` are for
the 3D sim (SimBot's simbot-physics) and are ignored here: a hull that should stop robots comes with an obstacle.

The robot is its bumper rectangle, standing on the floor under its center, or (`resolve_parts`) several rectangles
in robot coordinates, each with its own height range: the bumpers and an intake reaching out past them. `resolve`
pushes it out of anything it overlaps (translation only, using the separating axis theorem). `terrain` gives its
height and tilt from the floor under its wheels.
"""

import json
from collections.abc import Sequence
from dataclasses import dataclass
from math import asin, atan, cos, hypot, inf, radians, sin, sqrt
from pathlib import Path

from wpimath import Pose2d, Pose3d, Rotation3d, Translation2d

from utils.fieldFrame import field_file
from utils.units import meters

type Point = tuple[float, float]
type Point3 = tuple[float, float, float]

# Resolving one overlap can push into another (e.g. a corner between two walls), so repeat a few times
MAX_RESOLVE_PASSES = 4
MIN_POLYGON_POINTS = 3
# Overlaps this small are still resolved but not reported, so a robot sliding along a wall with a tiny
# heading error doesn't flicker in and out of contact
CONTACT_TOLERANCE: meters = 0.001
# How far a surface's points may be from one plane
FLATNESS_TOLERANCE: meters = 0.001
# Rounding allowance for points on an edge and for degenerate fits
EPSILON = 1e-9
FIELD_FILE_VERSION = 3
DEFAULT_FIELD = Path(__file__).parent / "fieldLayouts" / "rebuilt2026.json"


def read_field_file(path: Path = DEFAULT_FIELD) -> dict:
    """A field file's JSON in the robot code's field frame (`utils.fieldFrame`), marked with it."""
    return field_file(json.loads(path.read_text()))


def _dot(a: Point, b: Point) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


@dataclass(frozen=True)
class ConvexPolygon:
    """A convex polygon with its points stored counterclockwise. As an obstacle, it fills the heights from
    `bottom` to `top`."""

    name: str
    points: tuple[Point, ...]
    bottom: meters = 0.0
    top: meters = inf

    @classmethod
    def from_points(
        cls,
        name: str,
        points: list[Point],
        bottom: meters = 0.0,
        top: meters = inf,
    ) -> ConvexPolygon:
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
        return cls(name, tuple((float(x), float(y)) for x, y in points), bottom, top)

    @classmethod
    def rectangle(
        cls,
        name: str,
        center: Point,
        size: Point,
        rotation_rad: float = 0.0,
        bottom: meters = 0.0,
        top: meters = inf,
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
            bottom,
            top,
        )

    def contains(self, point: Point) -> bool:
        """Whether the point is inside or on the edge."""
        return all(_cross(a, b, point) >= -EPSILON for a, b in self.edges())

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
class RobotPart:
    """A rectangle of the robot in robot coordinates (x forward, y left) that collides with the field, filling the
    heights from `bottom` to `top` above the floor under the robot's center."""

    name: str
    center: Point
    size: Point
    bottom: meters = 0.0
    top: meters = inf

    def placed(self, pose: Pose2d) -> ConvexPolygon:
        """The part on the field at the robot's pose."""
        heading = pose.rotation().radians()
        c, s = cos(heading), sin(heading)
        x, y = self.center
        return ConvexPolygon.rectangle(
            self.name,
            (pose.x + x * c - y * s, pose.y + x * s + y * c),
            self.size,
            heading,
        )

    def grown(self, grow: meters) -> RobotPart:
        """The part `grow` longer and wider, about the same center."""
        return RobotPart(
            self.name,
            self.center,
            (self.size[0] + grow, self.size[1] + grow),
            self.bottom,
            self.top,
        )

    def to_json(self) -> dict[str, object]:
        """The part as a field file obstacle: `polygon` in robot coordinates, and `z`, its height range, unless it
        fills every height."""
        corners = ConvexPolygon.rectangle(self.name, self.center, self.size).points
        entry: dict[str, object] = {
            "name": self.name,
            "polygon": [[round(x, 4), round(y, 4)] for x, y in corners],
        }
        if self.bottom != 0.0 or self.top != inf:
            entry["z"] = [round(self.bottom, 4), round(self.top, 4)]
        return entry


@dataclass(frozen=True)
class Surface:
    """A flat patch of raised floor: its outline, and the plane z = a + b·x + c·y it lies in."""

    name: str
    outline: ConvexPolygon
    plane: tuple[float, float, float]

    @classmethod
    def from_points(cls, name: str, points: list[Point3]) -> Surface:
        if len(points) < MIN_POLYGON_POINTS:
            message = f"{name}: a surface needs at least {MIN_POLYGON_POINTS} points"
            raise ValueError(message)
        # Newell's method: the normal of the polygon's best-fit plane, through its centroid
        n = len(points)
        nx = ny = nz = 0.0
        for i in range(n):
            (x0, y0, z0), (x1, y1, z1) = points[i], points[(i + 1) % n]
            nx += (y0 - y1) * (z0 + z1)
            ny += (z0 - z1) * (x0 + x1)
            nz += (x0 - x1) * (y0 + y1)
        if abs(nz) < EPSILON * max(1.0, hypot(nx, ny)):
            message = f"{name}: a surface can't be vertical"
            raise ValueError(message)
        cx, cy, cz = (sum(p[k] for p in points) / n for k in range(3))
        plane = (cz + (nx * cx + ny * cy) / nz, -nx / nz, -ny / nz)
        if any(
            abs(plane[0] + plane[1] * x + plane[2] * y - z) > FLATNESS_TOLERANCE
            for x, y, z in points
        ):
            message = f"{name}: a surface's points must lie in one plane; split it into flat pieces"
            raise ValueError(message)
        outline = ConvexPolygon.from_points(name, [(x, y) for x, y, _ in points])
        return cls(name, outline, plane)

    def height_at(self, point: Point) -> meters | None:
        """The surface's height at the point, or None if the point isn't over it."""
        if not self.outline.contains(point):
            return None
        a, b, c = self.plane
        return a + b * point[0] + c * point[1]


@dataclass(frozen=True)
class FieldGeometry:
    name: str
    boundary: ConvexPolygon
    obstacles: tuple[ConvexPolygon, ...]
    surfaces: tuple[Surface, ...] = ()

    @classmethod
    def load(cls, path: Path = DEFAULT_FIELD) -> FieldGeometry:
        data = read_field_file(path)
        version = data.get("version", 1)
        if version > FIELD_FILE_VERSION:
            message = f"{path.name}: field file version {version} is newer than this code reads ({FIELD_FILE_VERSION})"
            raise ValueError(message)
        obstacles = []
        for entry in data.get("obstacles", []):
            if entry.get("stops") == "pieces":
                continue
            name = entry["name"]
            bottom, top = entry.get("z", (0.0, inf))
            if "polygon" in entry:
                obstacles.append(
                    ConvexPolygon.from_points(
                        name, [tuple(p) for p in entry["polygon"]], bottom, top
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
                        bottom,
                        top,
                    )
                )
        surfaces = tuple(
            Surface.from_points(entry["name"], [tuple(p) for p in entry["polygon"]])
            for entry in data.get("surfaces", [])
            if entry.get("stops") != "pieces"
        )
        boundary = ConvexPolygon.from_points(
            "boundary", [tuple(p) for p in data["boundary"]]
        )
        return cls(data.get("name", path.stem), boundary, tuple(obstacles), surfaces)

    def floor_height(self, point: Point) -> meters:
        """Height of the floor at a field point: the highest surface over it, or 0."""
        heights = [h for s in self.surfaces if (h := s.height_at(point)) is not None]
        return max(heights, default=0.0)

    def surfaces_under(self, points: Sequence[Point]) -> list[str]:
        """Names of the surfaces under any of the points."""
        return sorted(
            {
                s.name
                for s in self.surfaces
                for point in points
                if s.outline.contains(point)
            }
        )

    def resolve(
        self,
        pose: Pose2d,
        length: meters,
        width: meters,
        height: meters = inf,
        contact_tolerance: meters = CONTACT_TOLERANCE,
    ) -> tuple[Pose2d, list[str]]:
        """Move a robot with the given bumper size out of anything it overlaps. The robot fills the heights from
        the floor under its center up to `height` above it; obstacles outside that range are passed under or over.
        Pushes up to `contact_tolerance` are made but not reported.

        :return: The corrected pose and the names of what the robot is touching.
        """
        return self.resolve_parts(
            pose,
            [RobotPart("robot", (0.0, 0.0), (length, width), 0.0, height)],
            contact_tolerance,
        )

    def resolve_parts(
        self,
        pose: Pose2d,
        parts: Sequence[RobotPart],
        contact_tolerance: meters = CONTACT_TOLERANCE,
    ) -> tuple[Pose2d, list[str]]:
        """`resolve` for a robot made of several parts: each stays inside the boundary and out of the obstacles its
        height range overlaps. The whole robot moves (it isn't turned), by the deepest push first.

        :return: The corrected pose and the names of what the robot is touching.
        """
        contacts: list[str] = []
        for _ in range(MAX_RESOLVE_PASSES):
            ground = self.floor_height((pose.x, pose.y))
            pushes: list[tuple[str, Point | None]] = []
            for part in parts:
                robot = part.placed(pose)
                pushes.append(("boundary", _push_inside(robot, self.boundary)))
                pushes += [
                    (o.name, _push_out_of(robot, o))
                    for o in self.obstacles
                    if o.bottom < ground + part.top and o.top > ground + part.bottom
                ]
            hits = [(name, push) for name, push in pushes if push is not None]
            if not hits:
                break
            # Apply the deepest push first; others are rechecked on the next pass
            name, (dx, dy) = max(hits, key=lambda hit: hypot(*hit[1]))
            pose = Pose2d(pose.translation() + Translation2d(dx, dy), pose.rotation())
            if hypot(dx, dy) > contact_tolerance and name not in contacts:
                contacts.append(name)
        return pose, contacts

    def terrain(self, pose: Pose2d, wheels: Sequence[Point]) -> Pose3d:
        """The robot's 3D pose standing on the floor: the plane that best fits the floor under its wheels
        (robot coordinates) gives its height at the center, pitch (nose up is negative, as in WPILib), and roll
        (left side up is positive). Only the wheels touch the floor: the frame can pass through a ridge between
        them."""
        heading = pose.rotation().radians()
        c, s = cos(heading), sin(heading)
        heights = [
            self.floor_height((pose.x + u * c - v * s, pose.y + u * s + v * c))
            for u, v in wheels
        ]
        # Least squares z = z0 + b·u + c·v about the wheels' mean position
        n = len(wheels)
        mu = sum(u for u, _ in wheels) / n
        mv = sum(v for _, v in wheels) / n
        mh = sum(heights) / n
        suu = sum((u - mu) ** 2 for u, _ in wheels)
        svv = sum((v - mv) ** 2 for _, v in wheels)
        suv = sum((u - mu) * (v - mv) for u, v in wheels)
        suh = sum(
            (u - mu) * (h - mh) for (u, _), h in zip(wheels, heights, strict=True)
        )
        svh = sum(
            (v - mv) * (h - mh) for (_, v), h in zip(wheels, heights, strict=True)
        )
        det = suu * svv - suv * suv
        if abs(det) < EPSILON:  # fewer than three wheels off one line: no tilt to find
            slope_u = slope_v = 0.0
        else:
            slope_u = (suh * svv - svh * suv) / det
            slope_v = (svh * suu - suh * suv) / det
        z = mh - slope_u * mu - slope_v * mv
        pitch = -atan(slope_u)
        roll = asin(slope_v / sqrt(1.0 + slope_u**2 + slope_v**2))
        return Pose3d(pose.x, pose.y, z, Rotation3d(roll, pitch, heading))
