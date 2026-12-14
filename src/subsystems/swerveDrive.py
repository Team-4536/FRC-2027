from wpimath import (
    ChassisVelocities,
    SwerveDrive4Kinematics,
    SwerveModulePosition,
    Translation2d,
)

from subsystemBase import SubsystemBase


# TODO: Make a basic swerve drive class for 2027 that will own swerve modules and correctly set them with the drive method
class SwerveDrive(SubsystemBase):
    """Owns and controls the swerve drive train of our robot.
    - Includes the `drive` method to tell the robot how it should be driving.
    - Should have getter methods for things that will need to be accessed by the Odometry object, like calculated velocities of the robot or kinematics.
    """

    # TODO: This isn't a TODO, this is an ephemeral comment to note that the _ is there so that Ruff doesn't get mad at me
    def drive(self, _: ChassisVelocities) -> None:
        pass  # TODO: Actually write the drive code, lol

    def disabled(self) -> None:
        pass  # TODO: Stop motors AND configure them to a coasting mode after a short period of time has elapsed

    def get_kinematics(self) -> SwerveDrive4Kinematics:
        return SwerveDrive4Kinematics(
            *((Translation2d(),) * 4)
        )  # TODO: Replace with the actual kinematics object of the Swerve Drive class. This is here temporarily as a placeholder

    def get_module_positions(
        self,
    ) -> tuple[
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
        SwerveModulePosition,
    ]:
        # TODO: Replace with the actual module positions of the Swerve Drive class. This is here temporarily as a placeholder
        return (
            SwerveModulePosition(),
            SwerveModulePosition(),
            SwerveModulePosition(),
            SwerveModulePosition(),
        )
