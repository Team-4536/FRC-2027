"""Contains the numerical constants that are needed across our robot's codebase."""

from math import e as E
from math import pi as PI
from math import tau as TAU

from utils.units import inches_to_meters, meters, volts

BATTERY_VOLTS: volts = 12.0
NEAR_ZERO: float = 1e-4
MOTOR_BUS_ID: int = 0

MODULE_DISTANCE: meters = inches_to_meters(10.875)
