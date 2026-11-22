from typing import Self

from rev import (
    ClosedLoopConfig,
    FeedForwardConfig,
    LimitSwitchConfig,
    MAXMotionConfig,
    PersistMode,
    ResetMode,
    SoftLimitConfig,
    SparkBaseConfig,
    SparkClosedLoopController,
    SparkLimitSwitch,
    SparkMax,
    SparkMaxConfig,
    SparkRelativeEncoder,
    SparkSoftLimit,
)
from wpilib import CANPort

from utils import MatchData
from utils.constants import BATTERY_VOLTS, MOTOR_BUS_ID
from utils.units import (
    amperes,
    revolutions_per_minute,
    revolutions_per_minute_per_second,
    rotations,
    volt_per_revolution_per_minute,
    volt_per_revolution_per_minute_per_second,
    volts,
)

# TODO: Discuss whether it is worthwhile to include methods to easily create Spark Max Configs. Figure this out BEFORE making any
#       changes to the methods that are put in place to do this so that we do not waste time on a side project.
# - For oganization, we would can the config objects to be owned by their owner's class rather than being thrown in the bottom.
#   Having methods will make this easier because without it, we would need to import every single config object that we would need
#   into the subsystem's file which is messy and makes it harder to find the right classes.
# - This would also hopefully make it easier to know what to include in each configuration object.


class RevMotor:
    """Controls a Rev SparkMax motor and handles configuration, limits, the closed loop controller, etc..."""

    _ctrlr: SparkMax
    _pid: SparkClosedLoopController
    _encoder: SparkRelativeEncoder
    _sim_position: rotations
    _sim_velocity: revolutions_per_minute

    def __init__(self, *, device_id: int, can_port_id: int = MOTOR_BUS_ID) -> None:
        self._ctrlr = SparkMax(
            CANPort(can_port_id), device_id, SparkMax.MotorType.BRUSHLESS
        )
        self._pid = self._ctrlr.get_closed_loop_controller()
        self._encoder = self._ctrlr.get_encoder()
        self._sim_position = 0.0
        self._sim_velocity = 0.0

    def configure(self, *, config: SparkBaseConfig | RevMotorConfig) -> None:
        self._ctrlr.configure(
            config=(
                config
                if isinstance(config, SparkBaseConfig)
                else config.get_spark_base_config()
            ),
            reset_mode=ResetMode.RESET_SAFE_PARAMETERS,
            persist_mode=PersistMode.PERSIST_PARAMETERS,
        )

    def stop_motor(self) -> None:
        self.set_velocity(0.0)

    def get_forward_limit_switch(self) -> SparkLimitSwitch:
        return self._ctrlr.get_forward_limit_switch()

    def get_reverse_limit_switch(self) -> SparkLimitSwitch:
        return self._ctrlr.get_reverse_limit_switch()

    def get_forward_soft_limit(self) -> SparkSoftLimit:
        return self._ctrlr.get_forward_soft_limit()

    def get_reverse_soft_limit(self) -> SparkSoftLimit:
        return self._ctrlr.get_reverse_soft_limit()

    def set_velocity(self, rpm: revolutions_per_minute) -> None:
        self._pid.set_setpoint(
            setpoint=rpm,
            ctrl=SparkMax.ControlType.MAX_MOTION_VELOCITY_CONTROL,
        )
        if MatchData.is_simulation():
            self._sim_velocity = rpm
            self._sim_position += rpm * MatchData.dt / 60.0
            self._encoder.set_position(self._sim_position)

    def get_velocity(self) -> revolutions_per_minute:
        if MatchData.is_simulation():
            return self._sim_velocity
        return self._encoder.get_velocity().get()

    def set_position(self, rotation: rotations) -> None:
        self._pid.set_setpoint(setpoint=rotation, ctrl=SparkMax.ControlType.POSITION)
        if MatchData.is_simulation():
            self._sim_velocity = 0.0
            self._sim_position = rotation
            self._encoder.set_position(rotation)

    def get_position(self) -> rotations:
        if MatchData.is_simulation():
            return self._sim_position
        return self._encoder.get_position().get()

    def set_voltage(self, voltage: volts) -> None:
        self._ctrlr.set_voltage(voltage)

    def set_throttle(self, throttle: float) -> None:
        self.set_voltage(throttle * BATTERY_VOLTS)

    def get_encoder(self) -> SparkRelativeEncoder:
        return self._encoder

    def set_encoder(self, rotation: rotations) -> None:
        self._encoder.set_position(rotation)


class RevMotorConfig:
    """A Rev SparkMax configuration object to make an easy configuration."""

    _spark_max_config: SparkBaseConfig = SparkMaxConfig()

    _closed_loop_config: ClosedLoopConfig = ClosedLoopConfig()
    _limit_switch_config: LimitSwitchConfig = LimitSwitchConfig()
    _soft_limit_config: SoftLimitConfig = SoftLimitConfig()

    _feed_forward_config: FeedForwardConfig = FeedForwardConfig()
    _max_motion_config: MAXMotionConfig = MAXMotionConfig()

    @property
    def _base_config(self) -> SparkBaseConfig:
        return (
            self._spark_max_config
            .apply(
                (self._closed_loop_config)
                .apply(self._feed_forward_config)
                .apply(self._max_motion_config),
            )
            .apply(self._limit_switch_config)
            .apply(self._soft_limit_config)
        )

    def get_spark_base_config(self) -> SparkBaseConfig:
        return self._base_config

    def set_spark_max_config(
        self,
        *,
        current_limit: amperes = 15,
        inverted: bool = False,
        idle_break: bool = True,
        follower_mode_id: int | None = None,
    ) -> Self:
        if follower_mode_id is not None:
            self._spark_max_config = SparkMaxConfig().follow(follower_mode_id, inverted)

        self._spark_max_config = (
            SparkMaxConfig()
            .smart_current_limit(current_limit, current_limit)
            .set_idle_mode(
                SparkMaxConfig.IdleMode.BRAKE
                if idle_break
                else SparkMaxConfig.IdleMode.COAST,
            )
            .inverted(inverted)
            .voltage_compensation(12.0)
            .disable_follower_mode()
        )

        return self

    def set_closed_loop_config(
        self,
        *,
        p: float = 0.0,
        i: float = 0.0,
        d: float = 0.0,
        input_wrapping_min: float | None = None,
        input_wrapping_max: float | None = None,
    ) -> Self:
        # TODO: (Refer to the TODO at the top of the file first) The input range no longer has methods to set. Figure out how it is done in 2027.

        self._closed_loop_config = (
            ClosedLoopConfig()
            .pid(p, i, d)
            .position_wrapping_enabled(
                input_wrapping_min is not None and input_wrapping_max is not None,
            )
            # .positionWrappingInputRange(
            #     inputWrappingMin or 0.0,
            #     inputWrappingMax or 0.0,
            # )
        )

        return self

    def set_feed_forward_config(
        self,
        *,
        s: volts = 0.0,
        v: volt_per_revolution_per_minute = 0.0,
        a: volt_per_revolution_per_minute_per_second = 0.0,
        cos: volts = 0.0,
        cos_ratio: float = 0.0,
    ) -> Self:
        self._feed_forward_config = FeedForwardConfig().svacr(s, v, a, cos, cos_ratio)

        return self

    def set_max_motion_config(
        self,
        *,
        max_velocity: revolutions_per_minute,
        max_acceleration: revolutions_per_minute_per_second,
        allowed_profile_error: rotations,
    ) -> Self:
        self._max_motion_config = (
            MAXMotionConfig()
            .cruise_velocity(max_velocity)
            .max_acceleration(max_acceleration)
            .allowed_profile_error(allowed_profile_error)
        )

        return self

    def set_limit_switch_config(
        self,
        *,
        forward_limit: float = 0.0,
        forward_stop_moving: bool = True,
        forward_set_position: bool = True,
        forward_normally_closed: bool = True,
        reverse_limit: float = 0.0,
        reverse_stop_moving: bool = True,
        reverse_set_position: bool = True,
        reverse_normally_closed: bool = True,
    ) -> Self:
        config = LimitSwitchConfig()
        # TODO: (Refer to the TODO at the top of the file first) WPILib has removed the function to set whether each limit (forward and back) is enable or not--change this method to correct for this

        # if forwardEnabled:
        if True:
            behavior: LimitSwitchConfig.Behavior

            if forward_stop_moving:
                if forward_set_position:
                    behavior = (
                        LimitSwitchConfig.Behavior.STOP_MOVING_MOTOR_AND_SET_POSITION
                    )
                else:
                    behavior = LimitSwitchConfig.Behavior.STOP_MOVING_MOTOR
            elif forward_set_position:
                behavior = LimitSwitchConfig.Behavior.KEEP_MOVING_MOTOR_AND_SET_POSITION
            else:
                behavior = LimitSwitchConfig.Behavior.KEEP_MOVING_MOTOR

            config.forward_limit_switch_position(
                forward_limit
            ).forward_limit_switch_type(
                LimitSwitchConfig.Type.NORMALLY_OPEN
                if forward_normally_closed
                else LimitSwitchConfig.Type.NORMALLY_CLOSED,
            ).forward_limit_switch_trigger_behavior(behavior)

        # if reverseEnabled:
        if True:
            behavior: LimitSwitchConfig.Behavior

            if reverse_stop_moving:
                if reverse_set_position:
                    behavior = (
                        LimitSwitchConfig.Behavior.STOP_MOVING_MOTOR_AND_SET_POSITION
                    )
                else:
                    behavior = LimitSwitchConfig.Behavior.STOP_MOVING_MOTOR
            elif reverse_set_position:
                behavior = LimitSwitchConfig.Behavior.KEEP_MOVING_MOTOR_AND_SET_POSITION
            else:
                behavior = LimitSwitchConfig.Behavior.KEEP_MOVING_MOTOR

            config.reverse_limit_switch_position(
                reverse_limit
            ).reverse_limit_switch_type(
                LimitSwitchConfig.Type.NORMALLY_OPEN
                if reverse_normally_closed
                else LimitSwitchConfig.Type.NORMALLY_CLOSED,
            ).reverse_limit_switch_trigger_behavior(behavior)

        self._limit_switch_config = config

        return self

    def set_soft_limit_config(
        self,
        *,
        forward_enabled: bool = False,
        forward_limit: float = 0.0,
        reverse_enabled: bool = False,
        reverse_limit: float = 0.0,
    ) -> Self:
        self._soft_limit_config = (
            SoftLimitConfig()
            .forward_soft_limit_enabled(forward_enabled)
            .forward_soft_limit(forward_limit)
            .reverse_soft_limit_enabled(reverse_enabled)
            .reverse_soft_limit(reverse_limit)
        )

        return self
