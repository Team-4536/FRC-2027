"""DO NOT IMPORT FROM THIS MODULE DIRECTLY.

Instead, please import directly from utils.

i.e. `from utils import TimeData`, not `from utils._utilities import TimeData`
"""

from collections.abc import Callable
from math import atan2, cos, hypot, sin

from wpilib import Alliance, RobotBase, Timer, get_system_time
from wpilib import MatchState as _MatchState
from wpimath import Rotation2d, Translation2d

from subsystemBase import SubsystemBase
from utils.constants import BATTERY_VOLTS, NEAR_ZERO, PI, TAU
from utils.units import (
    meters,
    meters_per_second,
    radians,
    revolutions_per_minute,
    seconds,
    volts,
)


# Adapted from https://stackoverflow.com/questions/76249636/class-properties-in-python-3-11
class classproperty[T]:  # noqa: N801
    def __init__(self, func: Callable[..., T]) -> None:
        self.fget = func

    def __get__(self, _: object, owner: type) -> T:
        return self.fget(owner)


class TimeData(SubsystemBase):  # TODO: Update for 2027 code structure
    _match_time: Timer
    _phase_time: Timer

    _prev_time: seconds = 0.0
    _delta_time: seconds = 0.2
    _is_disabled: bool = True

    def __init__(self) -> None:
        super().__init__()

        self._match_time = Timer()
        self._phase_time = Timer()

        self._match_time.start()
        self._phase_time.start()

    def phase_init(self) -> None:
        self._phase_time.reset()
        self._phase_time.start()
        self._is_disabled = False

    def periodic(self) -> None:
        time = self._match_time.get()
        self._delta_time = time - self._prev_time
        self._prev_time = time

    def disabled(self) -> None:
        if not self._is_disabled:
            self._phase_time.reset()
            self._phase_time.start()
            self._is_disabled = True

    def publish(self) -> None:
        pass

    def is_disabled(self) -> bool:
        return self._is_disabled

    @property
    def dt(self) -> seconds:
        return self._delta_time

    @property
    def time_since_init(self) -> seconds:
        return self._match_time.get()

    @property
    def time_since_phase_init(self) -> seconds:
        return self._phase_time.get()


class MatchData:
    red_alliance: Alliance = Alliance.RED
    blue_alliance: Alliance = Alliance.BLUE
    time_data: TimeData = TimeData()

    @classproperty
    def dt(self) -> seconds:
        return MatchData.time_data.dt

    @classproperty
    def time_since_init(self) -> seconds:
        return MatchData.time_data.time_since_init

    @classproperty
    def time_since_phase_init(self) -> seconds:
        return MatchData.time_data.time_since_phase_init

    @staticmethod
    def get_time() -> seconds:  # TODO: Check if this has been moved or replaced
        return get_system_time()

    @staticmethod
    def is_simulation() -> bool:
        return RobotBase.is_simulation()

    @staticmethod
    def is_real() -> bool:
        return RobotBase.is_real()

    @staticmethod
    def is_autonomous() -> bool:
        return RobotBase.is_autonomous_enabled()

    @staticmethod
    def is_teleop() -> bool:
        return RobotBase.is_teleop_enabled()

    @staticmethod
    def is_disabled() -> bool:
        return RobotBase.is_disabled()

    @classproperty
    def alliance_side(self) -> Alliance | None:
        return _MatchState.get_alliance()

    @staticmethod
    def is_red() -> bool:
        return MatchData.alliance_side == MatchData.red_alliance

    @staticmethod
    def is_blue() -> bool:
        return MatchData.alliance_side == MatchData.blue_alliance


class Scalar:
    _deadzone: float
    _exponent: float
    _magnitude: float

    def __init__(
        self,
        deadzone: float = 0.1,
        exponent: float = 1.0,
        magnitude: float = 1.0,
    ) -> None:
        self.deadzone = deadzone
        self.exponent = exponent
        self.magnitude = magnitude

    def scale(self, x: float) -> float:
        sign_x = sign(x)
        x = abs(x)

        if x <= self._deadzone:
            return 0.0

        norm = min((x - self._deadzone) / (1.0 - self._deadzone), 1.0)

        return norm**self._exponent * self._magnitude * sign_x

    def __call__(self, x: float) -> float:
        return self.scale(x)

    @property
    def deadzone(self) -> float:
        return self._deadzone

    @deadzone.setter
    def deadzone(self, deadzone: float) -> None:
        self._deadzone = abs(deadzone)

    def set_deadzone(self, deadzone: float) -> None:
        self._deadzone = deadzone

    @property
    def exponent(self) -> float:
        return self._exponent

    @exponent.setter
    def exponent(self, exponent: float) -> None:
        self._exponent = abs(exponent)

    def set_exponent(self, exponent: float) -> None:
        self.exponent = exponent

    @property
    def magnitude(self) -> float:
        return self._magnitude

    @magnitude.setter
    def magnitude(self, magnitude: float) -> None:
        self._magnitude = abs(magnitude)

    def set_magnitude(self, magnitude: float) -> None:
        self.magnitude = magnitude


class CircularScalar:
    _linear_scalar: Scalar

    def __init__(
        self,
        deadzone: float = 0.1,
        exponent: float = 1.0,
        magnitude: float = 1.0,
    ) -> None:
        self._linear_scalar = Scalar(deadzone, exponent, magnitude)

    def scale(self, *, x: float, y: float) -> tuple[float, float]:
        if is_near_zero(y) and not is_near_zero(x):
            return self._linear_scalar(x), y
        if is_near_zero(x) and not is_near_zero(y):
            return x, self._linear_scalar(y)

        magnitude = self._linear_scalar(hypot(x, y))
        angle = atan2(y, x)

        x = magnitude * cos(angle)
        y = magnitude * sin(angle)

        return x, y

    def __call__(self, *, x: float, y: float) -> tuple[float, float]:
        return self.scale(x=x, y=y)

    @property
    def deadzone(self) -> float:
        return self._linear_scalar.deadzone

    def set_deadzone(self, deadzone: float) -> None:
        self._linear_scalar.set_deadzone(deadzone)

    @property
    def exponent(self) -> float:
        return self._linear_scalar.exponent

    def set_exponent(self, exponent: float) -> None:
        self._linear_scalar.set_exponent(exponent)

    @property
    def magnitude(self) -> float:
        return self._linear_scalar.magnitude

    def set_magnitude(self, magnitude: float) -> None:
        self._linear_scalar.set_magnitude(magnitude)


def lerp(x: float, y: float, t: float) -> float:
    """Linearly interpelate between two values."""
    return x + t * (y - x)


def is_near_zero(x: float) -> bool:
    """Return whether the magnitude of the input value is less than a small constant (1-e4)."""
    return abs(x) < NEAR_ZERO


def sign(x: float) -> int:
    """Return the sign of the input value, returning 0 if isNearZero(x) is true."""
    if is_near_zero(x):
        return 0
    if x > 0.0:
        return 1
    return -1


def rpm_to_mps(
    speed: revolutions_per_minute, circumference: meters
) -> meters_per_second:
    """Convert revolutions per minute into meters per second."""
    return speed / 60.0 * circumference


def mps_to_rpm(
    speed: meters_per_second, circumference: meters
) -> revolutions_per_minute:
    """Convert meters per second into revolutions per minute."""
    return speed / circumference * 60.0


def rpm_to_volts(rpm: revolutions_per_minute, max_rpm: revolutions_per_minute) -> volts:
    """Convert revolutions per minute into volts."""
    return (rpm / max_rpm) * BATTERY_VOLTS


def wrap_angle(angle: radians) -> radians:
    """Wrap the input angle into the range [0, 𝜏) if positive, otherwise wrap the angle into the range (-𝜏, 0]."""
    if is_near_zero(angle):
        return 0.0

    return angle % (TAU * sign(angle))


def inverse_tan(x: float, y: float) -> radians:
    """Return the inverse tangent of a point (x, y), taking both signs into account.

    :return: The inverse tangent in the range [0, 𝜏)
    """
    return atan2(y, x) % TAU


def get_tangent_angle(translation: Translation2d) -> radians:
    return inverse_tan(translation.y, translation.x) + PI / 2


def get_contributed_rotation(
    tangent_angle: radians, vector: Translation2d
) -> meters_per_second:
    if vector.norm() < NEAR_ZERO:
        return 0

    vector_angle = vector.angle() or Rotation2d()
    contributed_vector: float = cos(tangent_angle - vector_angle.radians())

    return vector.norm() * contributed_vector
