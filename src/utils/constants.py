"""Contains the numerical constants that are needed across our robot's codebase."""

from math import e as E
from math import pi as PI
from math import tau as TAU

from utils.units import inches_to_meters, meters, volts

BATTERY_VOLTS: volts = 12.0
NEAR_ZERO: float = 1e-4
MOTOR_BUS_ID: int = 0

# The 2026 field (REBUILT). WPILib 2027's field frame puts the origin at its middle, +x toward the blue alliance wall
FIELD_LENGTH: meters = 16.541
FIELD_WIDTH: meters = 8.069

MODULE_DISTANCE: meters = inches_to_meters(10.875)

# TODO: Placeholder until the 2027 robot exists: dino-juice-onshape's (the 2026 robot's model), measured on it
BUMPER_LENGTH: meters = inches_to_meters(32.5)  # front to back, outside the bumpers
BUMPER_WIDTH: meters = inches_to_meters(32.5)  # side to side, outside the bumpers
# Floor to the robot's highest point, mechanisms stowed (fits under a 2026 trench arm, 22.25 in up)
ROBOT_HEIGHT: meters = inches_to_meters(21)
