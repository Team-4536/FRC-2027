from typing import Any


class SubsystemManager:
    subsystems: tuple[Any]

    def __init__(self, subsystems: tuple[Any]) -> None:
        pass


class Inputs(SubsystemManager):
    pass


class Autos(SubsystemManager):
    pass
