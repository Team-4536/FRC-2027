from subsystemBase import SubsystemBase
from telem.odometry import Odometry
from telem.photonCameraClass import PhotonCameraClass
from utils.units import inches_to_meters, radians_to_degrees


class CameraManager(SubsystemBase):
    def __init__(self) -> None:
        super().__init__()

        self.photon_camera_right = PhotonCameraClass(
            "Camera1",
            15,
            -30,
            inches_to_meters(27 / 2) - (9 / 100),
            -(inches_to_meters(27 / 2) - (6.6 / 100)),
            (25.4 + 3.9) / 100 + inches_to_meters(0.5),
        )
        self.photon_camera_left = PhotonCameraClass(
            "Camera2",
            15,
            30 - radians_to_degrees(0.1),
            inches_to_meters(27 / 2) - (9 / 100),
            -(inches_to_meters(27 / 2) - (12.5 / 100)),
            (25.4 + 3.9) / 100 + inches_to_meters(0.5),
        )

    def update_cameras(self, odometry: Odometry) -> None:
        pass

        # self.photon_camera_right.update()
        # self.photon_camera_left.update()

        # if self.photon_camera_left.trustworthy:
        #     robotState.odometry.addVisionMeasurement(
        #         self.photon_camera_left.estimated_pose_2d,
        #         self.photon_camera_left.time_stamp,
        #     )
        # # if self.photonCameraMiddle.trustworthy:

        # #     robotState.odometry.addVisionMeasurement(
        # #         self.photonCameraMiddle.camEstPose2d, getTime()
        # #     )

        # if self.photon_camera_right.trustworthy:
        #     robotState.odometry.addVisionMeasurement(
        #         self.photon_camera_right.estimated_pose_2d,
        #         self.photon_camera_right.time_stamp,
        #     )

        # robotState.odometry.resetPose(robotState.odometry.getEstimatedPosition())

    def disabled(self) -> None:
        pass
