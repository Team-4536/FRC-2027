from commands2 import Command


class Autos:
    """Controls the subsystems during the autonomous phase of the match after selecting the path."""

    def get_autonomous_command(self) -> Command:
        return Command()
