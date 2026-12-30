from commands2 import Command, CommandScheduler, TimedCommandRobot
from wpimath import Pose2d, Rotation2d

from controls.autos import Autos
from controls.inputs import Inputs
from controls.subsystemManager import RobotSubsystems, SubsystemManager
from sim.swerveDriveSim import SwerveDriveSim
from sim.visionSim import VisionSim
from subsystems.swerveDrive import SwerveDrive
from telem.fieldGeometry import FieldGeometry
from telem.networkTablesMixin import NetworkTablesMixin
from telem.odometry import Odometry
from telem.vision import CAMERAS, Vision
from utils.constants import FIELD_LENGTH, FIELD_WIDTH
from utils.fieldFrame import from_2027
from utils.units import seconds

GYRO_CAN_ID = 31  # TODO: Update this ID to be the real one. This is just a placeholder


class Robot(NetworkTablesMixin, TimedCommandRobot):
    """An override of the TimedCommandRobot class to run the CommandScheduler and owns every part of the robot. Runs every 20ms, ideally."""

    autonomous_command: Command | None
    swerve_drive_sim: SwerveDriveSim | None
    vision_sim: VisionSim | None
    subsystem_manager: SubsystemManager

    def __init__(
        self, period: seconds = TimedCommandRobot.DEFAULT_PERIOD / 1000
    ) -> None:
        super().__init__(period=period)

        self.autonomous_command = None

        subsystems = RobotSubsystems(swerve_drive=SwerveDrive(period=self.get_period()))
        # TODO: Replace this with the real initial pose of the robot, or at least a good guess, if possible. For now
        # the blue wall's right corner, facing downfield: given in the 2027 frame (origin at the middle, +x toward the
        # blue wall), where Pose2d() put it in the 2026 frame
        init_pose = from_2027(
            Pose2d(FIELD_LENGTH / 2, FIELD_WIDTH / 2, Rotation2d.from_degrees(180.0))
        )

        odometry = Odometry(
            can_id=GYRO_CAN_ID,
            swerve_kinematics=subsystems.swerve_drive.get_kinematics(),
            swerve_module_positions=subsystems.swerve_drive.get_module_positions(),
            init_pose=init_pose,
            field=FieldGeometry.load(),
        )
        self.subsystem_manager = SubsystemManager(
            subsystems=subsystems,
            odometry=odometry,
            vision=Vision(odometry),
            inputs=Inputs(),
            autos=Autos(),
        )

        CommandScheduler.get_instance().register_subsystem(
            *self.subsystem_manager.get_subsystems()
        )

        self.swerve_drive_sim = None
        self.vision_sim = None
        if self.is_simulation():
            self.swerve_drive_sim = SwerveDriveSim(
                subsystems.swerve_drive, gyro_can_id=GYRO_CAN_ID, init_pose=init_pose
            )
            self.vision_sim = VisionSim(
                self.subsystem_manager.vision,
                CAMERAS,
                self.swerve_drive_sim.get_field_geometry(),
            )

    def robot_periodic(self) -> None:
        self.subsystem_manager.update_odometry()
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
        if self.swerve_drive_sim is not None:
            self.swerve_drive_sim.update(
                self.get_period(),
                on_blocks=self.subsystem_manager.odometry.is_on_blocks(),
            )
        if self.swerve_drive_sim is not None and self.vision_sim is not None:
            self.vision_sim.update(self.swerve_drive_sim.get_pose())
