# Robot code checklist

Things found while running MinuteBots robot code in simulation that are worth checking any robot program against.
Each says where it was found and whether it's fixed. A temporary home until there's a better one.

## Swerve drive

- **Module positions need signs.** Every module at `Translation2d(d, d)` puts all four wheels at one corner. Front left
  is (+, +), front right (+, −), back left (−, +), back right (−, −). Found on `epc-random-testing`; open.
- **Use what `optimize()` returns.** In robotpy 2027, `SwerveModuleVelocity.optimize()` and `cosine_scale()` return a
  new value (in 2026 they changed it in place), so discarding the result means no optimizing. Found on
  `epc-random-testing`; fixed on `sim-swerve-physics`.
- **Don't steer a stopped module.** At zero speed the kinematics keeps each module's last heading. Steering toward it
  anyway, a wheel sitting 90° from it chattered ±15° every loop, as `optimize()` picked the heading and its opposite in
  turn. Hold the current angle below a small speed (1 cm/s). Easiest to hit driving from a keyboard (exact 90° turns,
  sticks that drop to zero at once). Fixed on `sim-swerve-physics`.
- **Optimize with hysteresis.** `optimize()` switches between the heading and its opposite exactly at 90°. After an
  abrupt 90° turn (a keyboard's W then A) the wheel crossed that line every loop and the choice flipped with it: the
  robot stalled with its wheels fluttering 30°, cosine scaling cutting the drive to almost nothing, until the stick
  changed. Keep the last choice until the other is nearer by a margin (20°). Fixed on `sim-swerve-physics`: 2 of 16
  scripted 90° turns fluttered before, 0 of 32 after.

## Driver input

- **Deadbands stack.** WPILib 2027's controllers apply a 0.1 stick deadband by default; a `Scalar` with its own 0.1 on
  top turns a 0.15 stick into nothing. Keep one.
- **Heading reset on an easy button.** FRC-2027's Menu resets the heading (also while disabled); FRC-2026's Start
  resets the gyro. Pressed by accident with the robot not facing downfield, field-oriented driving goes off at an
  angle until it's reset again.

## Simulation

- **Run SPARK sims once per robot loop.** `SparkSim.iterate()` every 1 ms produced ~72,000 HALSim WebSocket messages a
  second, and the sim crashed (stack overflow in wpinet) once a HALSim client connected. Once per 20 ms loop is fine.
- **Gyro under stepped timing.** The NavX3 driver reads its sim device on its own wall-clock schedule, so with
  `pause_timing`/`step_timing` its reads lag and come back `None`, which `Gyroscope` turns into 0°. Test headings in
  real time.
- **Vision sim camera mounts.** `sim/visionSim.py` publishes each camera's 2D pose but not its height, pitch or
  vertical field of view (`robot_to_camera`, `vertical_fov_deg`), which `telem/vision.py`'s `CameraConfig` has.

## Field and alliance (FRC-2026, read from the code, not run)

- **Limelight on red.** `src/subsystems/limelights.py` reads `botpose_wpired` (red origin) into the blue-origin pose
  estimator on red. Hidden because the team is read once at startup, before the Driver Station gives an alliance.
  Read `botpose_wpiblue` always.
- **Start pose before the alliance is known.** `src/subsystemManager.py` picks the start pose at construction, when
  `getAlliance()` is still None, so it likely starts at the red pose until vision corrects it.

## Match data

- Neither FRC-2026 nor FRC-2027 reads game data or match time (FRC-2027 keeps its own timers).

## Libraries

- photonlibpy 2027.0.0a2 doesn't import on robotpy 2027.0.0a8 (`encodeTransform` uses pre-snake_case names).
- Phoenix 6 CANcoders (Phoenix 26.3 on robotpy 2027) don't appear over HALSim at all.
- FRC-2025's sim swaps in `RobotSimHAL`, so no HAL devices show over HALSim.
