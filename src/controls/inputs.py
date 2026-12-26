from commands2.button import CommandXboxController, Trigger
from wpimath import ChassisVelocities, Rotation2d

from utils import CircularScalar, MatchData, Scalar
from utils.constants import TAU
from utils.units import meters_per_second, radians_per_second


class Inputs:
    """Owns the XBox controller object and calculated what subsystems should be doing what during teleop.

    Driving (drive controller):
    - Left stick drives, right stick X rotates. Normally field-oriented: stick up drives away from your own
      driver station, whichever way the robot faces (uses odometry's field heading, so it follows the alliance).
    - Hold left bumper: robot-oriented (stick up drives toward the robot's front) until released.
    - Menu (Start): "the robot is facing away from my driver station right now" corrects odometry's heading,
      for when it's wrong (a brownout, or the robot placed facing the wrong way before vision sees a tag).
    """

    _drive_ctrlr: CommandXboxController
    _mech_ctrlr: CommandXboxController
    _robot_oriented: Trigger

    _linear_drive_scalar: Scalar
    _circular_drive_scalar: CircularScalar
    _linear_scalar: Scalar

    # TODO: Pick driver-friendly limits; the drivetrain tops out near SwerveModule.MAX_VELOCITY (about 4.9 m/s)
    MAX_VELOCITY: meters_per_second = 3.0
    MAX_ANGULAR_VELOCITY: radians_per_second = TAU / 2

    def __init__(self, drive_port: int = 0, mech_port: int = 1) -> None:
        self._drive_ctrlr = CommandXboxController(drive_port)
        self._mech_ctrlr = CommandXboxController(mech_port)
        self._robot_oriented = self._drive_ctrlr.left_bumper()

        self._linear_drive_scalar = Scalar(magnitude=self.MAX_ANGULAR_VELOCITY)
        self._circular_drive_scalar = CircularScalar(magnitude=self.MAX_VELOCITY)
        self._linear_scalar = Scalar()

    def periodic(self) -> None:
        pass

    @staticmethod
    def driver_forward() -> Rotation2d:
        """The field direction that is away from our driver station. WPILib 2027's field frame has +x pointing
        toward the blue alliance wall, so blue drives away along -x and red along +x."""
        return Rotation2d() if MatchData.is_red() else Rotation2d.from_degrees(180.0)

    def robot_oriented_held(self) -> bool:
        return self._robot_oriented.get_as_boolean()

    def heading_correction(self) -> Trigger:
        return self._drive_ctrlr.menu()

    def calculate_drive(self, field_heading: Rotation2d) -> ChassisVelocities:
        """Robot-relative velocities from the drive sticks, given the robot's heading on the field (from odometry)."""
        # Stick up is -y and stick left is -x; drive forward/left in the driver's frame
        vx, vy = self._circular_drive_scalar.scale(
            x=-self._drive_ctrlr.get_left_y(),
            y=-self._drive_ctrlr.get_left_x(),
        )

        # Stick right is positive X, but positive omega is counterclockwise (turning left)
        omega = self._linear_drive_scalar(-self._drive_ctrlr.get_right_x())

        velocities = ChassisVelocities(vx, vy, omega)
        if self.robot_oriented_held():
            return velocities
        # The sticks are relative to the driver; the robot's heading relative to the driver is its field heading
        # minus the driver's forward direction
        return velocities.to_robot_relative(field_heading - self.driver_forward())
