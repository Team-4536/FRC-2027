from enum import Enum, auto

from wpimath import ChassisVelocities

from subsystemBase import SubsystemBase
from subsystems.motor import RevMotor
from utils.units import radian, rotations_per_second


class TurretTarget(Enum):
    hub = auto()
    shuttle = auto()


class TurretMode(Enum):
    manual = auto()
    dynamic = auto()


class ExampleTurret(SubsystemBase):
    # Physical Components
    yaw_motor: RevMotor
    pitch_motor: RevMotor

    def __init__(self, *, yaw_motor_id: int, pitch_motor_id: int) -> None:
        self.yaw_motor = RevMotor(motor_id=yaw_motor_id)
        self.pitch_motor = RevMotor(motor_id=pitch_motor_id)

    def set_pitch(self, pitch: radian) -> None:
        pass

    def set_yaw(self, pitch: radian) -> None:
        pass

    def aim_to_target(self, target: TurretTarget) -> None:
        self.set_pitch(0)
        self.set_yaw(0)


class ExampleShooter(SubsystemBase):
    # Physical Components
    rev_motor: RevMotor
    shooter_motor: RevMotor

    def __init__(self, *, rev_motor_id: int, shooter_motor_id: int) -> None:
        self.rev_motor = RevMotor(motor_id=rev_motor_id)
        self.shooter_motor = RevMotor(motor_id=shooter_motor_id)

    def set_rev(self, rev: rotations_per_second) -> None:
        pass

    def set_shooter(self, shooter_speed: rotations_per_second) -> None:
        pass

    def shoot_to_target(self, target: TurretTarget) -> None:
        self.set_rev(0)
        self.set_shooter(0)


class ExampleSwerveDrive(SubsystemBase):
    def __init__(
        self,
        *,
        fl_drive_id: int,
        fr_drive_id: int,
        bl_drive_id: int,
        br_drive_id: int,
        fl_azimuth_id: int,
        fr_azimuth_id: int,
        bl_azimuth_id: int,
        br_azimuth_id: int,
        fl_encoder_id: int,
        fr_encoder_id: int,
        bl_encoder_id: int,
        br_encoder_id: int,
    ) -> None:
        pass

    def drive(self, velocities: ChassisVelocities) -> None:
        pass

    def disabled(self) -> None:
        pass
