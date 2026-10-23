from collections.abc import Callable
from typing import Any

from commands2 import Subsystem as Commands2Subsystem  # noqa: F401

from networkTablesMixin import NetworkTablesMixin


class SubsystemMethodError(Exception):
    def __init__(self, method_name: str, class_name: str) -> None:
        super().__init__(f"{method_name} method required in {class_name}")


class SubsystemBase(NetworkTablesMixin):
    """A subsystem class groups and controls a related set of motors and controls on the robot.

    - All subsystem attributes should be declared at the top of the class above __init__, and initialized by the end of __init__.
    """

    def __init__(self, *, table: str = "telemetry", inst: bool = True) -> None:
        """Call `super().__init__()` at the top of the subsystems __init__ to enable publishing.

        - Initialize all class variables that were not initialized at the class level
        """
        super().__init__(table=table, inst=inst)

    def phase_init(self) -> None:
        """Runs once when the match starts either teleoperated or autonomous."""
        self.__warn(self.phase_init)

    def periodic(self) -> None:
        """Runs every 20ms while the match is in either teleoperated or autonomous."""
        self.__warn(self.periodic)

    def robot_periodic(self) -> None:
        """Runs every 20ms, no matter what state the robot is in (including disabled and disconnected)."""

    def disabled(self) -> None:
        """Runs every 20ms while the match is not in teleoperated or autonomous (the robot is disabled).

        - Shut off all motors owned by the subsystem.
        """
        self.__warn(self.disabled)

    def __warn(self, method: Callable[..., Any]) -> None:
        raise SubsystemMethodError(
            method_name=getattr(method, "__name__", str(method)),
            class_name=self.__class__.__name__,
        )
