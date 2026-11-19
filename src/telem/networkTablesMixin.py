from collections.abc import Sequence
from typing import Any, ClassVar, Protocol, cast, runtime_checkable

from ntcore import NetworkTableInstance
from telemetry import TelemetryTable, get_table
from tunables import Tunable, publish


@runtime_checkable
class Struct(Protocol):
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
)


class NetworkTablesMixin:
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

    def log(
        self,
        name: str,
        value: NetworkTableType,
        *,
        is_tunable: bool = False,
        unit: str | None = None,
    ) -> None:
        if not is_tunable:
            if unit is None:
                self._table.log(name, value)
            else:
                self._table.log_unit(name, value, unit)
        else:
            is_tunable = Tunable(value)
            publish(name, Tunable)
            self._tunables[name] = is_tunable

    def get[T](self, name: str, default: T) -> T:
        tunable = self._tunables.get(name)
        if tunable is not None:
            value = tunable.get()
        else:
            table = NetworkTableInstance.get_default().get_table(self._table.get_path())
            value = table.get_entry(name).get_value().value()
        return cast(T, value)
