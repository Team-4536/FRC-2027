from enum import Enum, auto

from subsystemBase import SubsystemBase
from subsystems.revMotor import RevMotor
from utils.units import radians


class TurretTarget(Enum):
    hub = auto()
    shuttle = auto()


class TurretMode(Enum):
    manual = auto()
    dynamic = auto()


class Turret(SubsystemBase):
    # Physical Components
    yaw_motor: RevMotor
    pitch_motor: RevMotor

    def __init__(self, *, yaw_motor_id: int, pitch_motor_id: int) -> None:
        super().__init__()

        self.yaw_motor = RevMotor(device_id=yaw_motor_id)
        self.pitch_motor = RevMotor(device_id=pitch_motor_id)

    def set_pitch(self, pitch: radians) -> None:
        pass

    def set_yaw(self, pitch: radians) -> None:
        pass

    def aim_to_target(self, target: TurretTarget) -> None:
        self.set_pitch(0)
        self.set_yaw(0)

    def disabled(self) -> None:
        pass
