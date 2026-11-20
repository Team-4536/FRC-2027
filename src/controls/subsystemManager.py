from collections.abc import Iterable
from dataclasses import dataclass, fields
from typing import NamedTuple

from controls.autos import Autos
from controls.inputs import Inputs
from subsystemBase import SubsystemBase
from subsystems.swerveDrive import SwerveDrive
from telem.odometry import Odometry


class RobotSubsystems(NamedTuple):
    """The list of each of our physic subsystems (i.e. subsysems that controls or owns a physical component of our robot).
    - This list should not include any subsystem object, as some subsystem objects are not physical subsystems.
    """

    swerve_drive: SwerveDrive


@dataclass
class SubsystemManager:
    """Owns and runs."""

    subsystems: RobotSubsystems
    odometry: Odometry
    inputs: Inputs
    autos: Autos

    def __post_init__(self) -> None:
        """Defines and schedules all of the commands to run during teleop.
        - Commands should call local, private method to organize the code.
        """

    def get_subsystems(self) -> Iterable[SubsystemBase]:
        subsystems = list(self.subsystems)

        for field in fields(self):
            attr = getattr(self, field.name)
            if isinstance(attr, SubsystemBase):
                subsystems.append(attr)

        return subsystems

    def disabled(self) -> None:
        for subsystem in self.get_subsystems():
            subsystem.disabled()
