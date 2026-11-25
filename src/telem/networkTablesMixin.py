from collections.abc import Collection, Sequence
from typing import (
    Any,
    ClassVar,
    Protocol,
    SupportsFloat,
    SupportsIndex,
    cast,
    runtime_checkable,
)

from ntcore import NetworkTableInstance
from telemetry import TelemetryTable, get_table
from tunables import Tunable, publish


@runtime_checkable
class Struct(Protocol):
    """A runtime checkable that checks whether an object contains a WPIStruct property. If it does, it can be sent to the Network Tables safely as a "WPI Struct"."""

    WPIStruct: ClassVar[Any]


type NetworkTableType = (
    int
    | Sequence[int]
    | bool
    | Sequence[bool]
    | str
    | Sequence[str]
    | float
    | Sequence[float]
    | Struct
    | Sequence[Struct]
    | Any
)


class NetworkTablesMixin:
    """Mixes into subsystems and other class to give built-in support for publishing to the network tables using `self.log` and `self.get`."""

    _table: TelemetryTable
    _tunables: dict[str, Tunable]

    def __init__(
        self,
        table_str: str = "telemetry",
        inst: bool = False,
        *args: Any,  # noqa: ANN401
        **kwargs: Any,  # noqa: ANN401
    ) -> None:
        super().__init__(*args, **kwargs)

        if inst:
            table_str = f"{table_str}/{self.__class__.__name__}"

        self._table = get_table(table_str)
        self._tunables = {}

    # TODO: Add support to publish values to a different table, similar to the FRC-2026 NetworkTablesMixin
    # TODO: Test that publishing a tunable value works as intended
    def log(
        self,
        name: str,
        value: NetworkTableType,
        *,
        is_tunable: bool = False,
    ) -> None:
        if not is_tunable:
            if isinstance(value, Collection) and len(value) > 1:
                self._table.log(
                    name, value, element_type=type(cast(Sequence[Any], value)[0])
                )
            else:
                self._table.log(name, value)
        else:
            tunable = Tunable(value)
            publish(name, tunable)
            self._tunables[name] = tunable

    def log_unit(
        self, name: str, value: SupportsFloat | SupportsIndex, *, unit: str
    ) -> None:
        self._table.log_unit(name, value, unit=unit)

    # TODO: Add support to get values from a different table, similar to the FRC-2026 NetworkTablesMixin
    # TODO: Confirm that this method works as intended, including the [T] type parameter
    def get[T](self, name: str, default: T) -> T:
        tunable = self._tunables.get(name)
        if tunable is not None:
            value = tunable.get()
        else:
            table = NetworkTableInstance.get_default().get_table(self._table.get_path())
            value = table.get_entry(name).get_value().value()
        return cast(T, value)
