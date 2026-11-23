"""Physics simulation of the swerve drive, run from `Robot.simulation_periodic`.

The robot code runs unchanged: it commands the SPARK MAXes and reads the encoders and NavX like on a real
robot. Each loop this module reads what each SPARK is applying, runs a DC motor model for every drive and
azimuth motor, and writes the results back into the simulated SPARK encoders, CANcoders, and NavX. The
robot's true pose is integrated from the simulated module motion and published separately from the robot's
own odometry, so the two can be compared. The true pose is kept on the field by `sim/fieldCollision.py`.
"""

from pathlib import Path

from rev import SparkMaxSim
from wpilib import Field2d
from wpilib.simulation import DCMotorSim, RoboRioSim, SimDeviceSim
from wpimath import (
    DCMotor,
    Models,
    Pose2d,
    Rotation2d,
    SwerveModulePosition,
    Translation2d,
)

from sim.fieldCollision import DEFAULT_FIELD, FieldGeometry
from subsystems.swerveDrive import ModulePositions, SwerveDrive, SwerveModule
from telem.networkTablesMixin import NetworkTablesMixin
from utils.constants import TAU
from utils.units import (
    kilogram_square_meters,
    kilograms,
    meters,
    radians_per_second,
    revolutions_per_minute,
    seconds,
)

# TODO: Placeholder physical constants until the 2027 robot exists
ROBOT_MASS: kilograms = 55.0  # robot + battery + bumpers
AZIMUTH_MOI: kilogram_square_meters = 0.004  # one module's steering assembly
BUMPER_LENGTH: meters = 0.86  # front to back, outside the bumpers
BUMPER_WIDTH: meters = 0.86  # side to side, outside the bumpers

# The motor models run in 1 ms slices, which keeps the fast azimuth mechanism stable.
SUBSTEP: seconds = 0.001
# How often the simulated SPARK controllers run (SparkSim.iterate). Real SPARKs run their closed loop at about
# 1 kHz, but every iterate() changes several sim device values and HALSim sends a WebSocket message for each
# change: at 1 ms that was ~72,000 messages/s, which overflowed the HALSim server (a stack overflow in
# wpinet's WebSocket writer) as soon as SimBot connected.
CONTROLLER_STEP: seconds = 0.02

NAVX_SIM_DEVICE = "NavX3[{}]"


def _rad_per_sec_to_rpm(velocity: radians_per_second) -> revolutions_per_minute:
    return velocity / TAU * 60.0


class _SimulatedMotor:
    """A SPARK MAX and the mechanism it drives: the SPARK's applied output powers a DC motor model, and the
    model's velocity is fed back into the SPARK so its closed loop and encoder see it."""

    _spark_sim: SparkMaxSim
    _mechanism: DCMotorSim
    _gearing: float

    def __init__(
        self,
        spark_sim: SparkMaxSim,
        moi: kilogram_square_meters,
        gearing: float,
    ) -> None:
        gearbox = DCMotor.neo(1)
        self._spark_sim = spark_sim
        self._mechanism = DCMotorSim(
            Models.single_jointed_arm_from_physical_constants(gearbox, moi, gearing),
            gearbox,
        )
        self._gearing = gearing
        # Follow the Driver Station enable like a real SPARK, so outputs drop to zero while disabled
        self._spark_sim.use_driver_station_enable()

    def step(self, dt: seconds, vbus: float) -> None:
        """Advance the mechanism, holding the SPARK's output steady."""
        self._mechanism.set_input_voltage(self._spark_sim.get_applied_output() * vbus)
        self._mechanism.update(dt)

    def run_controller(self, dt: seconds, vbus: float) -> None:
        """Run the SPARK's closed loop and update its encoder from the mechanism."""
        motor_rpm = _rad_per_sec_to_rpm(
            self._mechanism.get_angular_velocity() * self._gearing
        )
        self._spark_sim.iterate(motor_rpm, vbus, dt)

    @property
    def mechanism_rotations(self) -> float:
        return self._mechanism.get_angular_position_rotations()

    @property
    def mechanism_velocity(self) -> radians_per_second:
        return self._mechanism.get_angular_velocity()

    @property
    def current(self) -> float:
        return abs(self._mechanism.get_current_draw())


class _SimulatedModule:
    _module: SwerveModule
    drive: _SimulatedMotor
    azimuth: _SimulatedMotor

    def __init__(self, module: SwerveModule) -> None:
        self._module = module
        wheel_radius = SwerveModule.WHEEL_DIAMETER / 2.0
        # Each wheel accelerates a quarter of the robot. This ignores how the modules push on each other, and
        # rotation inertia only comes from that quarter mass at the module, which is close enough for now.
        drive_moi = ROBOT_MASS / 4.0 * wheel_radius**2
        self.drive = _SimulatedMotor(
            SparkMaxSim(module.get_drive_motor().get_controller(), DCMotor.neo(1)),
            drive_moi,
            SwerveModule.DRIVE_GEARING,
        )
        self.azimuth = _SimulatedMotor(
            SparkMaxSim(module.get_azimuth_motor().get_controller(), DCMotor.neo(1)),
            AZIMUTH_MOI,
            SwerveModule.AZIMUTH_GEARING,
        )

    def step(self, dt: seconds, vbus: float) -> None:
        self.drive.step(dt, vbus)
        self.azimuth.step(dt, vbus)

    def run_controllers(self, dt: seconds, vbus: float) -> None:
        self.drive.run_controller(dt, vbus)
        self.azimuth.run_controller(dt, vbus)

    @property
    def angle(self) -> Rotation2d:
        return Rotation2d.from_rotations(self.azimuth.mechanism_rotations)

    @property
    def position(self) -> SwerveModulePosition:
        distance = self.drive.mechanism_rotations * SwerveModule.WHEEL_CIRCUMFERENCE
        return SwerveModulePosition(distance, self.angle)

    def write_absolute_encoder(self) -> None:
        sim_state = self._module.get_absolute_encoder().sim_state
        sim_state.set_raw_position(self.azimuth.mechanism_rotations)
        sim_state.set_velocity(self.azimuth.mechanism_velocity / TAU)


class SwerveDriveSim(NetworkTablesMixin):
    """Simulates the swerve drive's physics and owns the robot's true pose in simulation.
    - Publishes the true pose under `sim/` (`Field` and `true_pose`), next to the robot's own odometry field,
      and `contacts`: the names of the field elements the robot is pushing against.
    - Publishes once, for viewers like SimBot: `field_geometry` (the field file, as JSON) and `robot_footprint`
      (the bumper outline's corners in robot coordinates).
    - Call `update` once per robot loop from `simulation_periodic`.
    """

    _swerve_drive: SwerveDrive
    _modules: list[_SimulatedModule]
    _navx: SimDeviceSim
    _pose: Pose2d
    _boot_heading: Rotation2d
    _continuous_heading: float
    _last_positions: ModulePositions
    _field: Field2d
    _geometry: FieldGeometry
    _contacts: list[str]

    def __init__(
        self,
        swerve_drive: SwerveDrive,
        gyro_can_id: int,
        init_pose: Pose2d,
        field_file: Path = DEFAULT_FIELD,
    ) -> None:
        super().__init__(table_str="sim")

        self._swerve_drive = swerve_drive
        self._modules = [_SimulatedModule(m) for m in swerve_drive.get_modules()]
        self._navx = SimDeviceSim(NAVX_SIM_DEVICE.format(gyro_can_id))
        self._pose = init_pose
        # A real NavX reads 0 at power-on whichever way the robot faces, so the gyro reports heading relative to boot
        self._boot_heading = init_pose.rotation()
        self._continuous_heading = 0.0
        self._last_positions = self._module_positions()
        self._field = Field2d()
        self._geometry = FieldGeometry.load(field_file)
        self.log("field_geometry", field_file.read_text(), type_string="json")
        half_length, half_width = BUMPER_LENGTH / 2.0, BUMPER_WIDTH / 2.0
        self.log(
            "robot_footprint",
            [
                Translation2d(half_length, half_width),
                Translation2d(-half_length, half_width),
                Translation2d(-half_length, -half_width),
                Translation2d(half_length, -half_width),
            ],
            element_type=Translation2d,
        )
        self._pose, self._contacts = self._geometry.resolve(
            self._pose, BUMPER_LENGTH, BUMPER_WIDTH
        )
        self._write_sensors()

    def update(self, dt: seconds) -> None:
        vbus = RoboRioSim.get_vin_voltage()
        steps = max(1, round(dt / SUBSTEP))
        steps_per_controller_run = max(1, round(CONTROLLER_STEP / (dt / steps)))
        for step in range(1, steps + 1):
            for module in self._modules:
                module.step(dt / steps, vbus)
            if step % steps_per_controller_run == 0 or step == steps:
                controller_dt = dt / steps * ((step - 1) % steps_per_controller_run + 1)
                for module in self._modules:
                    module.run_controllers(controller_dt, vbus)

        positions = self._module_positions()
        twist = self._swerve_drive.get_kinematics().to_twist2d(
            self._last_positions, positions
        )
        self._last_positions = positions
        self._continuous_heading += twist.dtheta
        # Walls only push the robot sideways (no rotation), so the gyro heading still comes from the twist
        self._pose, self._contacts = self._geometry.resolve(
            self._pose + twist.exp(), BUMPER_LENGTH, BUMPER_WIDTH
        )

        # TODO: Feed motor currents into BatterySim to model voltage sag
        self._write_sensors()
        self._publish()

    def get_pose(self) -> Pose2d:
        return self._pose

    def get_field_geometry(self) -> FieldGeometry:
        return self._geometry

    def get_contacts(self) -> list[str]:
        return self._contacts

    def reset_pose(self, pose: Pose2d) -> None:
        """Teleport the simulated robot (the gyro and encoders keep counting, like picking up a real robot)."""
        heading_change = (pose.rotation() - self._pose.rotation()).radians()
        self._continuous_heading += heading_change
        self._pose, self._contacts = self._geometry.resolve(
            pose, BUMPER_LENGTH, BUMPER_WIDTH
        )
        self._write_sensors()

    def _module_positions(self) -> ModulePositions:
        fl, fr, bl, br = (m.position for m in self._modules)
        return (fl, fr, bl, br)

    def _write_sensors(self) -> None:
        for module in self._modules:
            module.write_absolute_encoder()

        # NavX3 headings are counterclockwise-positive, matching WPILib. `Yaw` wraps to ±180; `Angle` is continuous.
        # The NavX applies resetYaw() itself, so the sim always writes the heading since boot.
        yaw = (self._pose.rotation() - self._boot_heading).degrees()
        self._navx.get_double("Yaw").set(yaw)
        self._navx.get_double("Angle").set(self._continuous_heading / TAU * 360.0)

    def _publish(self) -> None:
        self._field.set_robot_pose(self._pose)
        self.log("Field", self._field)
        self.log("true_pose", self._pose)
        self.log("contacts", self._contacts, element_type=str)
