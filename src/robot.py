from commands2 import Command, CommandScheduler, TimedCommandRobot
from wpimath import Pose2d

from controls.autos import Autos
from controls.inputs import Inputs
from controls.subsystemManager import RobotSubsystems, SubsystemManager
from subsystems.shooter import Shooter
from subsystems.swerveDrive import SwerveDrive
from subsystems.turret import Turret
from telem.networkTablesMixin import NetworkTablesMixin
from telem.odometry import Odometry
from utils.constants import MODULE_DISTANCE
from utils.units import seconds


class Robot(NetworkTablesMixin, TimedCommandRobot):
    """An override of the TimedCommandRobot class to run the CommandScheduler and owns every part of the robot. Runs every 20ms, ideally."""

    autonomous_command: Command | None
    subsystem_manager: SubsystemManager

    def __init__(
        self, period: seconds = TimedCommandRobot.DEFAULT_PERIOD / 1000
    ) -> None:
        super().__init__(period=period)

        self.autonomous_command = None

        subsystems = RobotSubsystems(
            shooter=Shooter(rev_motor_id=10, shooter_motor_id=11),
            turret=Turret(yaw_motor_id=12, pitch_motor_id=13),
            swerve_drive=SwerveDrive(
                fl_drive_id=2,
                fr_drive_id=4,
                bl_drive_id=6,
                br_drive_id=8,
                fl_azimuth_id=1,
                fr_azimuth_id=3,
                bl_azimuth_id=5,
                br_azimuth_id=7,
                fl_encoder_id=21,
                fr_encoder_id=22,
                bl_encoder_id=23,
                br_encoder_id=24,
                module_dist=MODULE_DISTANCE,
            ),
        )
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
