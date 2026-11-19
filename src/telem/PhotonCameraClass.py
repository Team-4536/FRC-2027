# from typing import Literal

# from NetworkTablesMixin import NetworkTablesMixin
# from photonlibpy import EstimatedRobotPose
# from photonlibpy.photonCamera import PhotonCamera
# from photonlibpy.photonPoseEstimator import PhotonPoseEstimator
# from robotpy_apriltag import AprilTagField, AprilTagFieldLayout
# from wpimath import Pose2d, Rotation3d, Transform3d, Translation3d


# class PhotonCameraClass(NetworkTablesMixin):
class PhotonCameraClass:
    def __init__(
        self,
        camera_name: str,
        camPitch: float,
        camYaw: float,
        intCamX: float,
        intCamY: float,
        intCamZ: float,
    ) -> None:
        super().__init__()

        # self.camera_name = camera_name

        # self.camera = PhotonCamera(camera_name)
        # ROBOT_TO_CAM = Transform3d(
        #     Translation3d(intCamX, intCamY, intCamZ),
        #     Rotation3d.from_degrees(0.0, camPitch, camYaw),
        # )
        # self.camPoseEst = PhotonPoseEstimator(
        #     AprilTagFieldLayout.loadField(AprilTagField.k2026RebuiltWelded),
        #     ROBOT_TO_CAM,
        # )

        # self.result = 0
        # self.target = [-1, -1]
        # self.ambiguity = 1

        # self.estimated_robot_pose: EstimatedRobotPose | None = None
        # self.time_stamp: float | Literal[-1] = -1

    def update(self) -> None:
        pass

        # self.estimated_robot_pose = None
        # self.result = self.camera.getLatestResult()

        # if not self.result.hasTargets():
        #     self.ambiguity = 1
        #     self.running = False
        #     return

        # self.running = True
        # self.target = self.result.getTargets()
        # self.ambiguity = self.target[0].getPoseAmbiguity()
        # if (
        #     len(self.target) > 1
        #     and isinstance(
        #         self.camPoseEst.estimateCoprocMultiTagPose(self.result),
        #         EstimatedRobotPose,
        #     )
        #     and self.target[0].getPoseAmbiguity() < 0.16
        #     and self.target[1].getPoseAmbiguity() < 0.16
        # ):
        #     self.estimated_robot_pose = self.camPoseEst.estimateCoprocMultiTagPose(
        #         self.result
        #     )
        #     if self.estimated_robot_pose is not None:
        #         self.estimated_pose_2d = Pose2d(
        #             self.estimated_robot_pose.estimatedPose.x,
        #             self.estimated_robot_pose.estimatedPose.y,
        #             self.estimated_robot_pose.estimatedPose.rotation().z,
        #         )
        #         self.time_stamp = self.estimated_robot_pose.timestampSeconds

        # elif self.ambiguity < 0.15 and isinstance(
        #     self.camPoseEst.estimateLowestAmbiguityPose(self.result),
        #     EstimatedRobotPose,
        # ):
        #     self.estimated_robot_pose = self.camPoseEst.estimateLowestAmbiguityPose(
        #         self.result
        #     )
        #     if self.estimated_robot_pose is not None:
        #         pose_x, pose_y, _ = self.estimated_robot_pose.estimatedPose
        #         self.estimated_pose_2d = Pose2d(
        #             pose_x, pose_y, self.estimated_robot_pose.estimatedPose.rotation().z
        #         )

        #         self.time_stamp = self.estimated_robot_pose.timestampSeconds
