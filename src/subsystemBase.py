from collections.abc import Callable
from typing import Any

from commands2 import Subsystem as CommandsV2Subsystem

from telem.networkTablesMixin import NetworkTablesMixin


class SubsystemMethodError(Exception):
    """Error for when a subsystem that is missing one of the required methods."""

    def __init__(self, method_name: str, class_name: str) -> None:
        super().__init__(f"{method_name} method required in {class_name}")


class SubsystemBase(NetworkTablesMixin, CommandsV2Subsystem):
    """Our Subsystem template this includes both the commands `Subsystem` and the `NetworkTablesMixin`.
    `Commands Subsystem`: A robot subsystem. Subsystems are the basic unit of robot organization in the Command-based framework; they encapsulate low-level hardware objects (motor controllers, sensors, etc.) and provide methods through which they can be used by Commands. Subsystems are used by the CommandScheduler's resource management system to ensure multiple robot actions are not "fighting" over the same hardware; Commands that use a subsystem should include that subsystem in their commands2.Command.get_requirements method, and resources used within a subsystem should generally remain encapsulated and not be shared by other parts of the robot.
    """

    def __init__(self, *, table: str = "telemetry", inst: bool = True) -> None:
        super().__init__(table_str=table, inst=inst)

    def disabled(self) -> None:
        self.__warn(self.disabled)

    def periodic(self) -> None:
        self.publish()

    def publish(self) -> None:
        pass

    def __warn(self, method: Callable[..., Any]) -> None:
        raise SubsystemMethodError(
            method_name=getattr(method, "__name__", str(method)),
            class_name=self.__class__.__name__,
        )
