from subsystems.turret import TurretTarget

from subsystemBase import SubsystemBase
from subsystems.revMotor import RevMotor
from utils.units import revolutions_per_minute


class Shooter(SubsystemBase):
    # Physical Components
    rev_motor: RevMotor
    shooter_motor: RevMotor

    def __init__(self, *, rev_motor_id: int, shooter_motor_id: int) -> None:
        super().__init__()

        self.rev_motor = RevMotor(device_id=rev_motor_id)
        self.shooter_motor = RevMotor(device_id=shooter_motor_id)

    def set_rev(self, rev: revolutions_per_minute) -> None:
        pass

    def set_shooter(self, shooter_speed: revolutions_per_minute) -> None:
        pass

    def shoot_to_target(self, target: TurretTarget) -> None:
        self.set_rev(0)
        self.set_shooter(0)

    def disabled(self) -> None:
        pass
