"""Tests for the robot's collision shape: its bumpers, and the intake reaching out past them when deployed."""

import json
from math import isclose, pi

from wpimath import Pose2d, Rotation2d

from sim import robotShape
from telem.fieldGeometry import ConvexPolygon, FieldGeometry, RobotPart
from utils.constants import BUMPER_LENGTH

FRONT = BUMPER_LENGTH / 2  # the bumpers' front, from the robot's center
REACH = 0.6521  # the deployed intake's front, as modeled


def field_with_wall_at(x: float, *obstacles: ConvexPolygon) -> FieldGeometry:
    boundary = ConvexPolygon.from_points("boundary", [(0, 0), (x, 0), (x, 5), (0, 5)])
    return FieldGeometry("test", boundary, obstacles)


def test_deployed_intake_reaches_past_the_bumpers() -> None:
    intake = robotShape.intake(robotShape.INTAKE_DEPLOYED)
    assert isclose(intake.center[0] + intake.size[0] / 2, REACH)
    assert isclose(intake.size[1], 2 * 0.3429)
    assert isclose(intake.bottom, 0.0127)
    assert isclose(intake.top, 0.3318)


def test_stowed_intake_stands_inside_the_frame() -> None:
    # Model Primer moved the model there: the rollers' front comes back to 0.260 m, their top up to 0.510 m
    intake = robotShape.intake(robotShape.INTAKE_STOWED)
    assert isclose(intake.center[0] + intake.size[0] / 2, 0.2601, abs_tol=0.001)
    assert isclose(intake.top, 0.5104, abs_tol=0.002)
    assert intake.center[0] + intake.size[0] / 2 < FRONT
    # Past its limits it stays at them
    assert robotShape.intake(-pi) == intake
    assert robotShape.intake(1.0) == robotShape.intake(robotShape.INTAKE_DEPLOYED)


def test_deployed_intake_stops_at_the_wall() -> None:
    field = field_with_wall_at(10.0)
    pose = Pose2d(9.8, 2.5, Rotation2d())
    deployed, contacts = field.resolve_parts(pose, robotShape.robot_parts(robotShape.INTAKE_DEPLOYED))
    assert isclose(deployed.x, 10.0 - REACH)
    assert contacts == ["boundary"]
    stowed, _ = field.resolve_parts(pose, robotShape.robot_parts(robotShape.INTAKE_STOWED))
    assert isclose(stowed.x, 10.0 - FRONT)


def test_intake_turns_with_the_robot() -> None:
    # Facing the wall's way (+y) the intake hits it; backed up to it, the bumpers do
    field = field_with_wall_at(10.0)
    parts = robotShape.robot_parts(robotShape.INTAKE_DEPLOYED)
    facing, _ = field.resolve_parts(Pose2d(5.0, 4.9, Rotation2d.from_degrees(90)), parts)
    assert isclose(facing.y, 5.0 - REACH)
    backed, _ = field.resolve_parts(Pose2d(5.0, 4.9, Rotation2d.from_degrees(-90)), parts)
    assert isclose(backed.y, 5.0 - FRONT)


def test_intake_passes_over_what_is_lower_than_it() -> None:
    # Driving up to something past the bumpers: the intake's front is 1 cm into it. Under the rollers (1 cm high)
    # the robot carries on; taller (5 cm), the intake stops it
    def obstacle(top: float) -> ConvexPolygon:
        return ConvexPolygon.rectangle("thing", (5.0 + REACH + 0.04, 2.5), (0.1, 0.4), bottom=0.0, top=top)

    parts = robotShape.robot_parts(robotShape.INTAKE_DEPLOYED)
    pose = Pose2d(5.0, 2.5, Rotation2d())
    under, contacts = field_with_wall_at(10.0, obstacle(0.01)).resolve_parts(pose, parts)
    assert (under.x, contacts) == (5.0, [])
    blocked, contacts = field_with_wall_at(10.0, obstacle(0.05)).resolve_parts(pose, parts)
    assert isclose(blocked.x, 5.0 - 0.01)
    assert contacts == ["thing"]


def test_one_part_resolves_as_the_bumper_rectangle() -> None:
    field = field_with_wall_at(10.0)
    pose = Pose2d(9.9, 2.5, Rotation2d.from_degrees(30))
    part = RobotPart("robot", (0.0, 0.0), (0.8, 0.8), 0.0, 0.5)
    assert field.resolve_parts(pose, [part]) == field.resolve(pose, 0.8, 0.8, 0.5)


def test_parts_as_json() -> None:
    entry = robotShape.bumpers().to_json()
    assert entry["name"] == "bumpers"
    assert len(entry["polygon"]) == 4
    assert entry["z"][0] == 0.0
    json.dumps([part.to_json() for part in robotShape.robot_parts(0.0)])
