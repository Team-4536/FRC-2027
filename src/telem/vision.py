"""Vision pose estimates for odometry.

On the real robot, each camera's PhotonPoseEstimator produces estimates (photonlibpy's EstimatedRobotPose) that
are passed to `Vision.add_estimate`. That decides whether to trust each estimate and how much, then adds it to the
pose estimator. In simulation, `sim/visionSim.py` produces the same estimates from the simulated robot's true pose,
so this logic runs unchanged.
"""

import json
from dataclasses import dataclass
from pathlib import Path

from wpilib import Field2d, Timer
from wpimath import (
    Pose3d,
    Quaternion,
    Rotation3d,
    Transform3d,
    Translation3d,
)

from subsystemBase import SubsystemBase
from telem.odometry import Odometry
from utils.fieldFrame import field_bounds, tag_pose
from utils.units import degrees, inches_to_meters, meters, seconds

TAG_LAYOUT_FILE = Path(__file__).parent / "fieldLayouts" / "2026-rebuilt-welded.json"


@dataclass(frozen=True)
class CameraConfig:
    """Where a camera is mounted and what it can see. The lens values are placeholders until the 2027 cameras are chosen."""

    name: str
    robot_to_camera: Transform3d
    horizontal_fov: degrees = 70.0
    vertical_fov: degrees = 50.0
    width_px: int = 1280
    fps: float = 30.0
    latency: seconds = 0.035


# TODO: FRC-2026's mounting as placeholders, except pitch. FRC-2026 used +15°, which in WPILib (and PhotonVision)
# tilts the camera down; the cameras are physically tilted up, so this uses -15°. Also note both cameras have
# negative y (the robot's right side) and the "left" camera's yaw is 30° - 0.1 rad (about 24.3°).
_CAMERA_X: meters = inches_to_meters(27 / 2) - 0.09
_CAMERA_Z: meters = 0.293 + inches_to_meters(0.5)
CAMERAS = (
    CameraConfig(
        "Camera1",
        Transform3d(
            Translation3d(_CAMERA_X, -(inches_to_meters(27 / 2) - 0.066), _CAMERA_Z),
            Rotation3d.from_degrees(0.0, -15.0, -30.0),
        ),
    ),
    CameraConfig(
        "Camera2",
        Transform3d(
            Translation3d(_CAMERA_X, -(inches_to_meters(27 / 2) - 0.125), _CAMERA_Z),
            Rotation3d.from_degrees(0.0, -15.0, 30.0 - 5.7296),
        ),
    ),
)


def load_tag_layout(path: Path = TAG_LAYOUT_FILE) -> dict[int, Pose3d]:
    """AprilTag poses by ID, from a WPILib field layout JSON (robotpy 2027 has no AprilTagFieldLayout yet) in the 2027
    frame, turned into the robot code's field frame (`utils.fieldFrame`)."""
    tags = {}
    for tag in json.loads(path.read_text())["tags"]:
        t, q = tag["pose"]["translation"], tag["pose"]["rotation"]["quaternion"]
        tags[tag["ID"]] = tag_pose(
            Pose3d(
                Translation3d(t["x"], t["y"], t["z"]),
                Rotation3d(Quaternion(q["W"], q["X"], q["Y"], q["Z"])),
            )
        )
    return tags


@dataclass(frozen=True)
class VisionEstimate:
    """One camera's robot pose estimate, as PhotonPoseEstimator reports it (an EstimatedRobotPose), plus the
    target details the trust rules need."""

    camera: str
    pose: Pose3d
    timestamp: seconds  # when the image was captured, on Timer.get_monotonic_timestamp()'s clock
    tag_ids: tuple[int, ...]
    average_tag_distance: meters
    ambiguity: float = 0.0  # PhotonTrackedTarget.get_pose_ambiguity() for single-tag estimates; 0 for multi-tag


class Vision(SubsystemBase):
    """Decides which vision estimates to trust, and how much, before adding them to odometry.
    - Publishes the last accepted and rejected estimates as a Field2d (`Field`), plus counts.
    """

    # Standard deviations (x m, y m, heading rad) at 0 m, scaled up with distance squared (PhotonVision's example)
    SINGLE_TAG_STD_DEVS = (4.0, 4.0, 8.0)
    MULTI_TAG_STD_DEVS = (0.5, 0.5, 1.0)
    DISTANCE_SCALE: meters = 30.0
    MAX_SINGLE_TAG_DISTANCE: meters = 4.0
    MAX_AMBIGUITY = 0.15
    # A single tag can report low ambiguity and still pick the wrong (mirrored) solution, so it must also agree
    # with odometry. Multi-tag estimates are exempt so they can still correct badly drifted odometry.
    MAX_SINGLE_TAG_DISAGREEMENT: meters = 1.0
    MAX_HEIGHT: meters = (
        0.5  # a robot pose this far above or below the carpet is a bad solve
    )
    FIELD_MARGIN: meters = 0.5
    SHOW_ESTIMATE_FOR: seconds = (
        0.5  # after this long without a new estimate, stop showing the last one
    )

    _odometry: Odometry
    _field: Field2d
    _accepted: int
    _rejected: int
    _last_rejection: str
    _last_accepted_at: seconds
    _last_rejected_at: seconds

    def __init__(self, odometry: Odometry) -> None:
        super().__init__()
        self._odometry = odometry
        self._field = Field2d()
        self._accepted = 0
        self._rejected = 0
        self._last_rejection = ""
        self._last_accepted_at = self._last_rejected_at = -1e9

    def disabled(self) -> None:
        pass  # Keep using the cameras while disabled

    def periodic(self) -> None:
        # TODO: For each camera, read PhotonCamera results into a PhotonPoseEstimator and pass each estimate to
        # add_estimate. photonlibpy 2027.0.0a2 can't be imported with robotpy 2027.0.0a8 yet, so only the
        # simulator (sim/visionSim.py) provides estimates for now.
        self.log("accepted", self._accepted)
        self.log("rejected", self._rejected)
        self.log("last_rejection", self._last_rejection)
        # Don't leave stale estimates on the field once the cameras stop seeing tags
        now = Timer.get_monotonic_timestamp()
        if now - self._last_accepted_at > self.SHOW_ESTIMATE_FOR:
            self._field.get_robot_object().set_poses([])
        if now - self._last_rejected_at > self.SHOW_ESTIMATE_FOR:
            self._field.get_object("Rejected").set_poses([])
        self.log("Field", self._field)

    def add_estimate(self, estimate: VisionEstimate) -> bool:
        """Add an estimate to odometry if it's trustworthy.

        :return: Whether it was accepted.
        """
        reason = self._rejection_reason(estimate)
        pose = estimate.pose.to_pose2d()
        if reason:
            self._rejected += 1
            self._last_rejection = f"{estimate.camera}: {reason}"
            self._field.get_object("Rejected").set_pose(pose)
            self._last_rejected_at = Timer.get_monotonic_timestamp()
            return False

        base = (
            self.MULTI_TAG_STD_DEVS
            if len(estimate.tag_ids) > 1
            else self.SINGLE_TAG_STD_DEVS
        )
        scale = 1.0 + estimate.average_tag_distance**2 / self.DISTANCE_SCALE
        x, y, heading = (value * scale for value in base)
        self._odometry.add_vision_measurement(pose, estimate.timestamp, (x, y, heading))
        self._accepted += 1
        self._field.set_robot_pose(pose)
        self._last_accepted_at = Timer.get_monotonic_timestamp()
        return True

    def _rejection_reason(self, estimate: VisionEstimate) -> str:
        if not estimate.tag_ids:
            return "no tags"
        if abs(estimate.pose.z) > self.MAX_HEIGHT:
            return "pose off the floor"
        x_min, x_max, y_min, y_max = field_bounds()
        m = self.FIELD_MARGIN
        if not (
            x_min - m <= estimate.pose.x <= x_max + m
            and y_min - m <= estimate.pose.y <= y_max + m
        ):
            return "pose off the field"
        if len(estimate.tag_ids) == 1:
            return self._single_tag_rejection_reason(estimate)
        return ""

    def _single_tag_rejection_reason(self, estimate: VisionEstimate) -> str:
        if estimate.ambiguity > self.MAX_AMBIGUITY:
            return "ambiguous single tag"
        if estimate.average_tag_distance > self.MAX_SINGLE_TAG_DISTANCE:
            return "single tag too far"
        current = self._odometry.get_pose().translation()
        if (
            estimate.pose.to_pose2d().translation().distance(current)
            > self.MAX_SINGLE_TAG_DISAGREEMENT
        ):
            return "single tag disagrees with odometry"
        return ""
