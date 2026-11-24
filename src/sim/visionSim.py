"""Simulated AprilTag vision, run from `Robot.simulation_periodic` after the drivetrain sim.

For each camera, at its frame rate, works out which tags it could see from the robot's true pose: in front of the
camera and inside its field of view, close enough to be big enough in the image, facing the camera, and not
hidden behind a field obstacle. From those it makes the estimate PhotonPoseEstimator would report: the true
pose plus noise that grows with distance and shrinks with tag count, occasionally a wrong ("ambiguous") single-tag
solution, and a capture timestamp delivered after the pipeline latency. Estimates go to `Vision.add_estimate`,
the same path real camera results take.
"""

import json
import random
from dataclasses import dataclass
from math import acos, atan2, cos, degrees, hypot, radians, sin, tan

from wpilib import Timer
from wpimath import (
    Pose2d,
    Pose3d,
    Rotation2d,
    Rotation3d,
    TimeInterpolatablePose2dBuffer,
    Translation3d,
)

from telem.fieldGeometry import FieldGeometry
from telem.networkTablesMixin import NetworkTablesMixin
from telem.vision import CameraConfig, Vision, VisionEstimate, load_tag_layout
from utils.units import meters, seconds

TAG_SIZE: meters = 0.1651  # 6.5 in, the black square
MIN_TAG_PIXELS = 20.0  # smaller than this and the detector misses it
MAX_VIEW_ANGLE = radians(70)  # seen more edge-on than this, a tag isn't detected
FRAME_DROP_CHANCE = 0.02
# Cameras run on their own clocks, out of step with each other and the robot loop, and their latency varies
# from frame to frame, so frames from two cameras can arrive out of capture order
LATENCY_JITTER: seconds = 0.025
OCCLUSION_MIN_DISTANCE: meters = 0.1  # closer than this, skip the line-of-sight check

# Noise (one standard deviation) at 0 m, growing with distance squared. Placeholders until compared with real logs.
MULTI_TAG_XY: meters = 0.015
MULTI_TAG_HEADING_DEG = 0.5
SINGLE_TAG_XY: meters = 0.04
SINGLE_TAG_HEADING_DEG = 2.0
HEIGHT_NOISE: meters = 0.02


@dataclass(frozen=True)
class _SeenTag:
    id: int
    distance: meters
    view_angle: float  # radians between the tag's facing direction and the camera


@dataclass
class _Camera:
    config: CameraConfig
    max_range: meters
    next_capture: seconds = 0.0
    visible: tuple[int, ...] = ()


class VisionSim(NetworkTablesMixin):
    """Feeds simulated camera estimates to `Vision`, in the order they'd arrive (not always capture order).
    - Publishes under `sim/vision/`: the tag layout once (`tag_ids`, `tag_poses`), the camera setup once
      (`cameras`, JSON), and each loop the cameras' field poses (`camera_poses`) and what each camera sees
      (`<camera>/visible_tags`), plus `out_of_order`: how many estimates arrived after a newer one.
    """

    def __init__(
        self,
        vision: Vision,
        cameras: tuple[CameraConfig, ...],
        field: FieldGeometry,
        seed: int = 4536,
    ) -> None:
        super().__init__(table_str="sim/vision")
        self._vision = vision
        self._field = field
        self._tags = load_tag_layout()
        self._random = random.Random(seed)  # noqa: S311 - simulation noise, seeded so runs repeat
        self._pending: list[tuple[seconds, VisionEstimate]] = []
        self._true_poses = TimeInterpolatablePose2dBuffer(1.0)
        self._newest_delivered: seconds = 0.0
        self._out_of_order = 0
        self._cameras = []
        start = Timer.get_monotonic_timestamp()
        for index, config in enumerate(cameras):
            focal_px = config.width_px / 2 / tan(radians(config.horizontal_fov) / 2)
            camera = _Camera(config, TAG_SIZE * focal_px / MIN_TAG_PIXELS)
            # Spread the cameras' first frames across a frame period, so they aren't in step
            camera.next_capture = start + index / len(cameras) / config.fps
            self._cameras.append(camera)

        ids = sorted(self._tags)
        self.log("tag_ids", ids, element_type=int)
        self.log("tag_poses", [self._tags[i] for i in ids], element_type=Pose3d)
        self.log(
            "cameras",
            json.dumps([
                {
                    "name": c.config.name,
                    "horizontal_fov_deg": c.config.horizontal_fov,
                    "max_range": round(c.max_range, 2),
                }
                for c in self._cameras
            ]),
            type_string="json",
        )

    def update(self, true_pose: Pose2d) -> None:
        now = Timer.get_monotonic_timestamp()
        self._true_poses.add_sample(now, true_pose)
        for camera in self._cameras:
            # Frames are captured between robot loops; use the robot's pose at each capture
            while camera.next_capture <= now:
                captured = camera.next_capture
                camera.next_capture += 1 / camera.config.fps
                pose = self._true_poses.sample(captured) or true_pose
                seen = self._visible_tags(camera, Pose3d(pose))
                camera.visible = tuple(tag.id for tag in seen)
                if seen and self._random.random() > FRAME_DROP_CHANCE:
                    estimate = self._estimate(camera.config, pose, seen, captured)
                    latency = camera.config.latency + self._random.uniform(
                        0, LATENCY_JITTER
                    )
                    self._pending.append((captured + latency, estimate))

        # Deliver in arrival order
        self._pending.sort(key=lambda item: item[0])
        while self._pending and self._pending[0][0] <= now:
            _, estimate = self._pending.pop(0)
            if estimate.timestamp < self._newest_delivered:
                self._out_of_order += 1
            self._newest_delivered = max(self._newest_delivered, estimate.timestamp)
            self._vision.add_estimate(estimate)
        self._publish(Pose3d(true_pose))

    def get_out_of_order_count(self) -> int:
        return self._out_of_order

    def _visible_tags(self, camera: _Camera, robot: Pose3d) -> list[_SeenTag]:
        config = camera.config
        camera_pose = robot.transform_by(config.robot_to_camera)
        seen = []
        for tag_id, tag in self._tags.items():
            # Tag position in the camera's frame: +x out of the lens, +y left, +z up
            relative = tag.relative_to(camera_pose).translation()
            if relative.x <= 0.0:
                continue
            if abs(degrees(atan2(relative.y, relative.x))) > config.horizontal_fov / 2:
                continue
            if abs(degrees(atan2(relative.z, relative.x))) > config.vertical_fov / 2:
                continue
            distance = relative.norm()
            if distance > camera.max_range:
                continue
            # A tag faces along its +x axis; compare that with the direction to the camera
            facing = Translation3d(1.0, 0.0, 0.0).rotate_by(tag.rotation())
            to_camera = camera_pose.translation() - tag.translation()
            cos_angle = (
                facing.x * to_camera.x + facing.y * to_camera.y + facing.z * to_camera.z
            ) / to_camera.norm()
            view_angle = _acos(cos_angle)
            if view_angle > MAX_VIEW_ANGLE:
                continue
            if self._blocked(camera_pose, tag):
                continue
            seen.append(_SeenTag(tag_id, distance, view_angle))
        return seen

    def _blocked(self, camera_pose: Pose3d, tag: Pose3d) -> bool:
        """Whether a field obstacle is in the way: the line of sight crosses its outline at a height it fills."""
        start = (camera_pose.x, camera_pose.y)
        # Stop just short of the tag so the obstacle it's mounted on doesn't count
        dx, dy = tag.x - camera_pose.x, tag.y - camera_pose.y
        length = hypot(dx, dy)
        if length < OCCLUSION_MIN_DISTANCE:
            return False
        shortened = (length - 0.05) / length
        end = (camera_pose.x + dx * shortened, camera_pose.y + dy * shortened)
        rise = (tag.z - camera_pose.z) * shortened
        for obstacle in self._field.obstacles:
            for a, b in obstacle.edges():
                along = _crossing(start, end, a, b)
                if along is not None and (
                    obstacle.bottom <= camera_pose.z + along * rise <= obstacle.top
                ):
                    return True
        return False

    def _estimate(
        self,
        config: CameraConfig,
        true_pose: Pose2d,
        seen: list[_SeenTag],
        timestamp: seconds,
    ) -> VisionEstimate:
        average = sum(tag.distance for tag in seen) / len(seen)
        growth = 1.0 + average**2 / 10.0
        ambiguity = 0.0
        pose = true_pose
        if len(seen) > 1:
            xy, heading = MULTI_TAG_XY * growth, radians(MULTI_TAG_HEADING_DEG) * growth
        else:
            xy, heading = (
                SINGLE_TAG_XY * growth,
                radians(SINGLE_TAG_HEADING_DEG) * growth,
            )
            tag = seen[0]
            # A single tag seen head-on and from far away has two similar-looking solutions
            ambiguity = min(
                1.0, 0.02 + 0.02 * tag.distance + 0.08 * cos(tag.view_angle)
            )
            if self._random.random() < ambiguity:
                pose = _mirror_about_tag(true_pose, self._tags[tag.id])
        noisy = Pose3d(
            Translation3d(
                pose.x + self._random.gauss(0, xy),
                pose.y + self._random.gauss(0, xy),
                self._random.gauss(0, HEIGHT_NOISE),
            ),
            Rotation3d(
                0, 0, pose.rotation().radians() + self._random.gauss(0, heading)
            ),
        )
        return VisionEstimate(
            camera=config.name,
            pose=noisy,
            timestamp=timestamp,
            tag_ids=tuple(tag.id for tag in seen),
            average_tag_distance=average,
            ambiguity=ambiguity,
        )

    def _publish(self, robot: Pose3d) -> None:
        self.log(
            "camera_poses",
            [
                robot.transform_by(c.config.robot_to_camera).to_pose2d()
                for c in self._cameras
            ],
            element_type=Pose2d,
        )
        self.log("out_of_order", self._out_of_order)
        for camera in self._cameras:
            self.log(
                f"{camera.config.name}/visible_tags",
                list(camera.visible),
                element_type=int,
            )


def _acos(x: float) -> float:
    return acos(min(1.0, max(-1.0, x)))


def _mirror_about_tag(pose: Pose2d, tag: Pose3d) -> Pose2d:
    """The wrong half of a single-tag ambiguity: the robot reflected across the line out of the tag's face."""
    tx, ty = tag.x, tag.y
    normal = tag.rotation().z
    nx, ny = cos(normal), sin(normal)

    def reflect(x: float, y: float) -> tuple[float, float]:
        vx, vy = x - tx, y - ty
        along = vx * nx + vy * ny
        return tx + 2 * along * nx - vx, ty + 2 * along * ny - vy

    x, y = reflect(pose.x, pose.y)
    ahead_x, ahead_y = reflect(
        pose.x + pose.rotation().cos(), pose.y + pose.rotation().sin()
    )
    return Pose2d(x, y, Rotation2d(atan2(ahead_y - y, ahead_x - x)))


def _crossing(
    p1: tuple[float, float],
    p2: tuple[float, float],
    q1: tuple[float, float],
    q2: tuple[float, float],
) -> float | None:
    """Where segment p1→p2 crosses segment q1→q2, as a fraction of the way from p1, or None if they don't."""

    def side(
        a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]
    ) -> float:
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    d1, d2 = side(q1, q2, p1), side(q1, q2, p2)
    d3, d4 = side(p1, p2, q1), side(p1, p2, q2)
    if d1 * d2 < 0 and d3 * d4 < 0:
        return d1 / (d1 - d2)
    return None
