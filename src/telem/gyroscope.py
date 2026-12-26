from wpilib import OnboardIMU
from wpimath import Rotation2d

# TODO: Set to how Systemcore is mounted on the robot (FLAT, LANDSCAPE or PORTRAIT); it decides which axis is yaw
MOUNT_ORIENTATION = OnboardIMU.MountOrientation.FLAT


class Gyroscope:
    """The robot's heading, from Systemcore's onboard IMU.
    - Stands in for the NavX: robotpy-navx 2027.0.0a1 doesn't load with robotpy 2027.1 (no newer build yet).
    - In simulation, the drivetrain physics (`sim/swerveDriveSim.py`) writes the IMU's sim values.
    """

    def __init__(self) -> None:
        self._imu = OnboardIMU(MOUNT_ORIENTATION)

    def getRotation2d(self) -> Rotation2d:  # noqa: N802
        return self._imu.get_rotation2d()
