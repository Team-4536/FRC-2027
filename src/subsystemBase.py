from collections.abc import Callable
from typing import Any

from commands2 import Subsystem as CommandsV2Subsystem

from telem.networkTablesMixin import NetworkTablesMixin


class SubsystemMethodError(Exception):
    def __init__(self, method_name: str, class_name: str) -> None:
        super().__init__(f"{method_name} method required in {class_name}")


class SubsystemBase(NetworkTablesMixin, CommandsV2Subsystem):
    def __init__(self, *, table: str = "telemetry", inst: bool = True) -> None:
        super().__init__(table_str=table, inst=inst)

    def disabled(self) -> None:
        self.__warn(self.disabled)

    def __warn(self, method: Callable[..., Any]) -> None:
        raise SubsystemMethodError(
            method_name=getattr(method, "__name__", str(method)),
            class_name=self.__class__.__name__,
        )
