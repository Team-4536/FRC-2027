from commands2 import Command, CommandScheduler, TimedCommandRobot
from wpimath import Pose2d

from controls.autos import Autos
from controls.inputs import Inputs
from controls.subsystemManager import RobotSubsystems, SubsystemManager
from subsystems.swerveDrive import SwerveDrive
from telem.networkTablesMixin import NetworkTablesMixin
from telem.odometry import Odometry
from utils.units import seconds

class tuff(*tuffArgs):
    tuffArgs.

class Robot(NetworkTablesMixin, TimedCommandRobot):
    """An override of the TimedCommandRobot class to run the CommandScheduler and owns every part of the robot. Runs every 20ms, ideally."""

    autonomous_command: Command | None
    subsystem_manager: SubsystemManager

    def __init__(
        self, period: seconds = TimedCommandRobot.DEFAULT_PERIOD / 1000
    ) -> None:
        #super().__init__(period=period) # super is the parent class

        super(TimedCommandRobot).__init__(period=period) # super(TimedCommandRobot) uses the object of the parent class

        self.autonomous_command = None

        subsystems = RobotSubsystems(swerve_drive=SwerveDrive())

        self.subsystem_manager = SubsystemManager(
            subsystems=subsystems,
            odometry=Odometry(
                can_id=31,  # TODO: Update this ID to be the real one. This is just a placeholder
                swerve_kinematics=subsystems.swerve_drive.get_kinematics(),
                swerve_module_positions=subsystems.swerve_drive.get_module_positions(),
                init_pose=Pose2d(),  # TODO: Replace this with the real initial pose of the robot, or at least a good guess, if possible
            ),
            inputs=Inputs(),
            autos=Autos(),
        )

        CommandScheduler.get_instance().register_subsystem(
            *self.subsystem_manager.get_subsystems()
        )

    def robot_periodic(self) -> None:
        CommandScheduler.get_instance().run()

    def autonomous_init(self) -> None:
        self.autonomous_command = self.subsystem_manager.autos.get_autonomous_command()
        if self.autonomous_command is not None:
            self.autonomous_command.schedule()

    def teleop_init(self) -> None:
        if self.autonomous_command is not None:
            self.autonomous_command.cancel()
            self.autonomous_command = None

    def disabled_init(self) -> None:
        self.disabled_periodic()

    def disabled_periodic(self) -> None:
        self.subsystem_manager.disabled()

    def autonomous_periodic(self) -> None:
        pass

    def teleop_periodic(self) -> None:
        pass

    def simulation_periodic(self) -> None:
        pass
