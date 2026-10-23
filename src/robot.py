from commands2 import TimedCommandRobot

from subsystems.exampleSubsystems import (
    ExampleShooter,
    ExampleSwerveDrive,
    ExampleTurret,
)
from utils.units import seconds


class Robot(TimedCommandRobot):
    example_shooter: ExampleShooter
    example_swerve_drive: ExampleSwerveDrive
    example_turret: ExampleTurret

    def __init__(
        self, period: seconds = TimedCommandRobot.DEFAULT_PERIOD / 1000
    ) -> None:
        TimedCommandRobot.__init__(self, period)

        self.example_shooter = ExampleShooter(rev_motor_id=0, shooter_motor_id=1)
        self.example_swerve_drive = ExampleSwerveDrive(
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
        )
        self.example_turret = ExampleTurret(yaw_motor_id=0, pitch_motor_id=1)

    def robot_periodic(self) -> None:
        pass

    def autonomous_init(self) -> None:
        pass

    def autonomous_periodic(self) -> None:
        pass

    def teleop_init(self) -> None:
        pass

    def teleop_periodic(self) -> None:
        pass

    def disabled_init(self) -> None:
        pass

    def disabled_periodic(self) -> None:
        pass
