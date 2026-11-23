from navx import Navx
from wpimath import Rotation2d

from utils.units import degrees


class Gyroscope(Navx):
    """Wraps the Navx gyroscope object so readings are never `None` (the NavX returns `None` until data arrives).
    - In simulation, the drivetrain physics (`sim/swerveDriveSim.py`) writes the NavX's sim device, so nothing here is simulation specific.
    """

    def getYaw(self) -> degrees:  # noqa: N802
        return super().getYaw() or 0.0

    def getAngle(self) -> degrees:  # noqa: N802
        return super().getAngle() or 0.0

    def getRotation2d(self) -> Rotation2d:  # noqa: N802
        return super().getRotation2d() or Rotation2d()
