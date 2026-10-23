from commands2 import TimedCommandRobot

from utils.units import seconds


class Robot(TimedCommandRobot):
    def __init__(
        self, period: seconds = TimedCommandRobot.DEFAULT_PERIOD / 1000
    ) -> None:
        TimedCommandRobot.__init__(self, period)

    def robot_periodic(self) -> None:
        pass

    def autonomous_init(self) -> None:
        pass

    def autonomous_periodic(self) -> None:
        pass

    def teleop_init(self) -> None:
        pass

    def teleop_periodic(self) -> None:
        pass

    def disabled_init(self) -> None:
        pass

    def disabled_periodic(self) -> None:
        pass
