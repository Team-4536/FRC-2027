from collections.abc import Callable, Sequence
from contextlib import suppress
from enum import Enum
from functools import partial
from typing import Any, ClassVar, Protocol, cast, runtime_checkable

from ntcore import NetworkTable, NetworkTableInstance, Value

debugging: bool = True

type NetworkType = (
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


@runtime_checkable
class Struct(Protocol):
    WPIStruct: ClassVar[Any]


class Publisher[T](Protocol):
    def set(self, value: T) -> None: ...


class Entry[T](Protocol):
    def get(self) -> T: ...


class Topic(Protocol):
    def publish(self) -> Publisher[Any]: ...


class EntryTopic[T_in, T_out](Protocol):
    def get_entry(self, default_value: T_in) -> Entry[T_out]: ...


class NetworkTablesMixin:
    _default_table_path: str

    _publishers: dict[str, Publisher[Any]] = {}
    _tables: dict[str, NetworkTable] = {}
    _entries: dict[str, Entry[Any]] = {}

    def __init__(self, *, table: str = "telemetry", inst: bool = False) -> None:
        if inst:
            table = f"{table}/{self.__class__.__name__}"
        self._default_table_path = table

        table_object = self._tables.get(table)
        if table_object is None:
            table_object = NetworkTableInstance.get_default().get_table(table)
        self._tables[table] = table_object

    def __publish(
        self,
        name: str,
        value: object,
        topic_fn: Callable[[str], Topic],
        *subtables: str,
        debug: bool,
    ) -> None:
        if not debugging and debug:
            return

        if subtables:
            name = "/".join((*subtables, name))

        pub = self._publishers.get(name)
        if pub is None:
            pub = topic_fn(name).publish()
            self._publishers[name] = pub

        with suppress(TypeError):
            pub.set(value)

    def public_string(
        self, name: str, value: str, *subtables: str, debug: bool = False
    ) -> None:
        self.__publish(
            name, value, self._get_table().get_string_topic, *subtables, debug=debug
        )

    def publish_string_array(
        self, name: str, value: Sequence[str], *subtables: str, debug: bool = False
    ) -> None:
        self.__publish(
            name,
            value,
            self._get_table().get_string_array_topic,
            *subtables,
            debug=debug,
        )

    def public_integer(
        self, name: str, value: int, *subtables: str, debug: bool = False
    ) -> None:
        self.__publish(
            name, value, self._get_table().get_integer_topic, *subtables, debug=debug
        )

    def publish_integer_array(
        self, name: str, value: Sequence[int], *subtables: str, debug: bool = False
    ) -> None:
        self.__publish(
            name,
            value,
            self._get_table().get_integer_array_topic,
            *subtables,
            debug=debug,
        )

    def publish_float(
        self, name: str, value: float, *subtables: str, debug: bool = False
    ) -> None:
        self.__publish(
            name, value, self._get_table().get_float_topic, *subtables, debug=debug
        )

    def publish_float_array(
        self, name: str, value: Sequence[float], *subtables: str, debug: bool = False
    ) -> None:
        self.__publish(
            name,
            value,
            self._get_table().get_float_array_topic,
            *subtables,
            debug=debug,
        )

    def publish_boolean(
        self, name: str, value: bool, *subtables: str, debug: bool = False
    ) -> None:
        self.__publish(
            name, value, self._get_table().get_boolean_topic, *subtables, debug=debug
        )

    def publish_boolean_array(
        self, name: str, value: Sequence[bool], *subtables: str, debug: bool = False
    ) -> None:
        self.__publish(
            name,
            value,
            self._get_table().get_boolean_array_topic,
            *subtables,
            debug=debug,
        )

    def publish_struct(
        self, name: str, value: Struct, *subtables: str, debug: bool = False
    ) -> None:
        topic_fn = partial(self._get_table().get_struct_topic, type=value.__class__)
        self.__publish(name, value, topic_fn, *subtables, debug=debug)

    def publish_struct_array(
        self, name: str, value: Sequence[Struct], *subtables: str, debug: bool = False
    ) -> None:
        topic_fn = self._get_table().get_string_array_topic
        self.__publish(name, list(value), topic_fn, *subtables, debug=debug)

    def publish_any(
        self, name: str, value: NetworkType, *subtables: str, debug: bool = False
    ) -> None:
        if isinstance(value, Struct):
            self.publish_struct(name, value, *subtables, debug=debug)
            return
        if isinstance(value, Sequence) and all(isinstance(v, Struct) for v in value):
            self.publish_struct_array(
                name, cast(Sequence[Struct], value), *subtables, debug=debug
            )
            return
        if isinstance(value, Enum):
            self.public_string(name, value.name, *subtables, debug=debug)
            return
        if isinstance(value, bool):
            self.publish_boolean(name, value, *subtables, debug=debug)
            return
        if subtables:
            name = "/".join((*subtables, name))

        type_str = type(value).__name__
        pub = self._publishers.get(name)
        if pub is None:
            topic = self._get_table().get_topic(name)
            pub = topic.generic_publish(type_str)
            self._publishers[name] = pub

        with suppress(TypeError):
            pub.set(Value.make_value(value))

    def __get[T, Topic_T: EntryTopic[Any, Any]](
        self, name: str, topic_fn: Callable[[str], Topic_T], *subtables: str, default: T
    ) -> T:
        if subtables:
            name = "/".join((*subtables, name))

        entry = self._entries.get(name)
        if entry is None:
            entry = topic_fn(name).get_entry(default)
            self._entries[name] = entry

        return entry.get()

    def _get_table(self, table_name: str | None = None) -> NetworkTable:
        if table_name is None:
            table_name = self._default_table_path

        table = self._tables.get(table_name)
        if table is None:
            table = NetworkTableInstance.get_default().get_table(table_name)
            self._tables[table_name] = table

        return table

    def get_string(
        self, name: str, table: str | None = None, *subtables: str, default: str
    ) -> str:
        return self.__get(
            name, self._get_table(table).get_string_topic, *subtables, default=default
        )

    def get_string_array(
        self,
        name: str,
        table: str | None = None,
        *subtables: str,
        default: Sequence[str],
    ) -> Sequence[str]:
        return self.__get(
            name,
            self._get_table(table).get_string_array_topic,
            *subtables,
            default=list(default),
        )

    def get_integer(
        self, name: str, table: str | None = None, *subtables: str, default: int
    ) -> int:
        return self.__get(
            name, self._get_table(table).get_integer_topic, *subtables, default=default
        )

    def get_integer_array(
        self,
        name: str,
        table: str | None = None,
        *subtables: str,
        default: Sequence[int],
    ) -> Sequence[int]:
        return self.__get(
            name,
            self._get_table(table).get_integer_array_topic,
            *subtables,
            default=list(default),
        )

    def get_float(
        self, name: str, table: str | None = None, *subtables: str, default: float
    ) -> float:
        return self.__get(
            name, self._get_table(table).get_float_topic, *subtables, default=default
        )

    def get_float_array(
        self,
        name: str,
        table: str | None = None,
        *subtables: str,
        default: Sequence[float],
    ) -> Sequence[float]:
        return self.__get(
            name,
            self._get_table(table).get_float_array_topic,
            *subtables,
            default=list(default),
        )

    def get_boolean(
        self, name: str, table: str | None = None, *subtables: str, default: bool
    ) -> bool:
        return self.__get(
            name, self._get_table(table).get_boolean_topic, *subtables, default=default
        )

    def get_boolean_array(
        self,
        name: str,
        table: str | None = None,
        *subtables: str,
        default: Sequence[bool],
    ) -> Sequence[bool]:
        return [
            bool(x)
            for x in self.__get(
                name,
                self._get_table(table).get_boolean_array_topic,
                *subtables,
                default=[int(b) for b in default],
            )
        ]
