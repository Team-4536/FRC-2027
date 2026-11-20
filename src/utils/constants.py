"""Contains the numerical constants that are needed across our robot's codebase."""

from math import e as E  # noqa: F401
from math import pi as PI  # noqa: F401
from math import tau as TAU  # noqa: F401

from utils.units import inches_to_meters, meters, volts

BATTERY_VOLTS: volts = 12.0
NEAR_ZERO: float = 1e-4
MOTOR_BUS_ID: int = 0

MODULE_DISTANCE: meters = inches_to_meters(10.875)
