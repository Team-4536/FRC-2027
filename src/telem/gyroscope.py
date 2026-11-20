from navx import Navx, Status
from wpimath import Rotation2d

from utils import MatchData
from utils.units import degrees, radians_per_second


class Gyroscope(Navx):
    """Wraps the Navx gyroscope object to add support for simulating the robot's gyro."""

    _sim_yaw: Rotation2d = Rotation2d()
    _angle_adjustment: Rotation2d = Rotation2d()

    def resetYaw(self) -> Status:  # noqa: N802
        self._sim_yaw = Rotation2d()
        return super().resetYaw()

    def getYaw(self) -> degrees:  # noqa: N802
        if MatchData.is_simulation():
            return self._sim_yaw.degrees()
        return super().getYaw() or 0.0

    def getAngle(self) -> degrees:  # noqa: N802
        if MatchData.is_simulation():
            return self._sim_yaw.degrees() - self._angle_adjustment.degrees()
        return super().getAngle() or 0.0

    def getRotation2d(self) -> Rotation2d:  # noqa: N802
        if MatchData.is_simulation():
            return self._sim_yaw - self._angle_adjustment
        return super().getRotation2d() or Rotation2d()

    def update(self, angular_velocity: radians_per_second) -> None:
        """Must be called every 20ms or cycle to adjust the simulated values of the gyroscope."""
        self._sim_yaw += Rotation2d(angular_velocity * MatchData.dt)
