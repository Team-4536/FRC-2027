# Physics simulation in FRC-2027

This covers the simulation work on the `sim-swerve-physics` branch (2026-11-23 to 2026-11-26): what it simulates,
how, why it's built the way it is, how it was checked, and what's left. Code paths are under `src/` unless noted.

## Why it exists

robotpy 2027's `robotpy sim` no longer loads pyfrc's `physics.py`, so nothing moved a simulated robot. The goal was a
simulation honest enough to test the real robot code against: the code runs unchanged, commanding SPARK MAXes and
reading encoders, CANcoders and the NavX exactly as on a robot. The physics lives in `sim/` and runs from
`Robot.simulation_periodic` (`robot.py`), which steps the robot sim, then the vision sim, every loop. Nothing in
`sim/` runs on a real robot.

The simulation also publishes what really happened (the robot's true pose, what it's touching, the field) under
`/Telemetry/sim/`, next to the robot's own estimates, so the two can be compared. SimBot draws all of it.

## Pieces

| File | What it does |
| --- | --- |
| `sim/robotSim.py` | The whole robot: picks the physics, owns the true pose, writes the IMU, publishes for viewers |
| `sim/swerveDriveSim.py` | The drivetrain: motors, steering, wheel traction, encoders |
| `sim/chassisPhysics.py` | What the two physics share: the chassis's state and interface, the robot's mass |
| `sim/flatPhysics.py` | The default physics: chassis motion, collisions, ramps |
| `sim/mujocoPhysics.py` | 3D physics on MuJoCo (`SIMBOT_PHYSICS=mujoco`), with the game pieces |
| `sim/robotShape.py` | The robot's collision shape: bumpers, plus the intake on its four-bar arc |
| `sim/visionSim.py` | Simulated AprilTag cameras feeding the real vision code |
| `telem/fieldGeometry.py` | Field walls, obstacles and ramps, shared by the sim and the robot code |
| `telem/fieldLayouts/rebuilt2026.json` | The 2026 field's colliders (Model Primer's export) |
| `telem/vision.py` | Vision trust rules (real robot code), fed by the vision sim in simulation |
| `telem/odometry.py` | Odometry fixes found with the sim: field clamp, late vision frames |
| `tools/wallTest.py` | A repeatable driving script that measures odometry drift |
| `tests/` | pytest for field geometry, robot shape, odometry and vision |

## The drivetrain (`sim/swerveDriveSim.py`)

### Motors and controllers

Each SPARK MAX gets a REV `SparkMaxSim`, which runs the SPARK's own onboard closed loop, so the robot's PID
configuration is exercised as written. Steering is a WPILib `DCMotorSim` (NEO, 21.4:1, 0.004 kg·m² per module). Drive
torque is worked out from the NEO model: current from the SPARK's applied voltage less back-EMF, clamped to the
40 A limit (`SwerveModule.DRIVE_CURRENT_LIMIT`, shared with the real config), times 6.12:1 gearing. A robot pushing a
wall therefore stalls its motors at the current limit instead of spinning its wheels freely. The SPARKs follow the
Driver Station enable, so outputs drop to zero when disabled. `iterate()` leaves motor current as NaN, so the sim
writes the model's.

The SPARK controllers run once per 20 ms loop, not at a real SPARK's ~1 kHz. Each `iterate()` changes several sim
device values, and HALSim WebSocket sends one message per change: at 1 ms that was about 72,000 messages a second,
and the sim crashed (a stack overflow in wpinet's WebSocket writer) as soon as SimBot connected. At 20 ms it's about
5,200 a second, and steering still settles about as fast (280 ms vs 260 ms).

### Traction

The chassis is a rigid body (55 kg, its moment of inertia a uniform square plate's) pushed by each wheel's friction
on the carpet. Per wheel:

- Slip is how fast the tread moves over the carpet, along the wheel and across it.
- Friction grows with slip up to μ (1.1, treaded wheels on carpet) times the wheel's share of the weight, reached at
  0.02 m/s of slip; past that the wheel slides at the capped force.
- While gripping, the force is stiff (proportional to slip), so the wheel's speed is solved implicitly to stay stable;
  once sliding, an explicit update is fine. The carpet pushes back on the wheel as hard as the wheel pushes the robot.

Physics runs in 0.5 ms slices (about 0.4 ms of CPU per 20 ms loop). The true pose comes from the chassis, not the
wheels, so wheel slip (wall hits, sharp direction changes, driving at an angle into a wall) shows up as odometry
error, as on a real robot.

Placeholders until the 2027 robot exists: mass, frame size, steering and wheel inertia, friction.

### Collisions (`sim/flatPhysics.py`, `telem/fieldGeometry.py`)

The field file (JSON, meters, WPILib field coordinates) has a convex `boundary` and convex `obstacles`. The robot is
a set of rectangles in robot coordinates (`RobotPart`), each with its own height band. Every 5 ms, `resolve_parts`
pushes the robot out of anything it overlaps (translation only, separating axis theorem, up to 4 passes for
corners). Walls don't bounce: velocity into a wall the robot touches is removed on every physics step. To know what
it's touching while resting against something (not overlapping), it probes with bumpers 2 mm bigger; any overlap of
that probe counts as touching. That fixed a robot pinned 1–2 mm short of a trench arm reporting no contact in about
one run in three.

Field file version 2 adds heights:

- An obstacle's optional `"z": [bottom, top]` is the height range it fills. A robot only hits an obstacle its own
  height band overlaps, so it drives under a trench arm (0.565 m up) but not into a hub.
- `surfaces` are flat convex patches that raise the floor (a ramp is one or more patches sharing a name).

### The robot's shape (`sim/robotShape.py`)

Measured on `dino-juice-onshape` (the 2026 robot's model, prepared in Model Primer): 32.5 in bumpers, 21 in tall
(`utils/constants.py`), and the intake's rollers, which reach 0.24 m past the bumpers when deployed and stand inside
the frame when stowed. The rollers' assembly stays level on a four-bar, so it's one box carried on the arc its pin
makes about the arms' pivot. `/Telemetry/sim/intake_angle` sets it: 0 deployed (the default), −π/2 stowed, the same
convention as Model Primer's "Intake" mechanism. Until there's an intake subsystem to call `set_intake_angle`, a viewer
can set it. The parts are published as `sim/robot_colliders` (`{"version": 1, "parts": [...]}`).

### Ramps and tilt

`FieldGeometry.terrain` fits a plane to the floor under the four wheels for the robot's height, pitch and roll. The
2026 bumps (two 15° slopes to about 0.165 m) tilt the robot as it crosses. Driving isn't otherwise affected: there's
no gravity along the slope yet.

### Sensors written back (`sim/robotSim.py`, `sim/swerveDriveSim.py`)

- SPARK encoders and currents, and each module's CANcoder (position and velocity).
- NavX3 (`NavX3[<id>]` sim device): `Yaw` (±180°) and `Angle` (continuous), counterclockwise positive, always
  since boot (the NavX applies `resetYaw()` itself); `Pitch`, `Roll` and `Quaternion6`; turn rate; and acceleration
  in robot coordinates, including the spike when the robot hits a wall (about 15 g at 3 m/s). Pitch and roll signs
  follow WPILib's `Rotation3d` and haven't been checked against a real NavX3.

### Published under `/Telemetry/sim/`

`Field` and `true_pose` (the true pose), `robot_pose3d` (with height and tilt), `contacts` and `surfaces` (what it's
touching and standing on), `drive_currents`, `field_geometry` (the field file, JSON), `robot_footprint`,
`robot_colliders` and `intake_angle`.

## The 2026 field

The colliders started hand-measured from FIRST's REBUILT field model (hubs, trenches with their solid base and
overhead arm, towers, bumps). `rebuilt2026.json` is now **Model Primer's export** of that model (Playing Field 5):
50 obstacles and 8 ramp patches, measured on the parts themselves, and named by a convention SimBot relies on
("Blue Trench arm, left"). It adds outpost chutes at the alliance walls, the hubs' tops and deflectors, and the
tower rungs and gussets one by one. The model is the source of truth; the JSON is generated.

Tests check that the field is 16.541 m long (as WPILib's layout has it), and that red is blue turned 180° about the
field's middle (REBUILT is point-symmetric, not mirrored). The exception is the trench arms, which are mirrored
because each trench's hinged arm is on the same side. Straddling a bump's ridge is level within 0.1°.

## Vision (`sim/visionSim.py`, `telem/vision.py`)

The simulated cameras feed the same `Vision.add_estimate` path real camera results would take. For each camera, at
its frame rate, from the true pose, a tag is seen if it's:

- in front of the camera and inside its field of view,
- at least 20 px across (6.5 in tags),
- seen less than 70° edge-on,
- not hidden behind a field obstacle (only where the line of sight passes through the heights the obstacle fills).

From the seen tags it makes the estimate PhotonPoseEstimator would report: the true pose at capture time plus noise
that grows with distance squared and shrinks with tag count, occasionally a mirrored ("ambiguous") single-tag
solution, 2% dropped frames, and delivery after the pipeline latency with up to 25 ms of jitter. Cameras run out of
step with each other, so frames can arrive out of capture order, as on a robot.

The trust rules in `telem/vision.py` are real robot code: reject estimates off the floor or field, and single-tag
estimates that are ambiguous (over 0.15), far (over 4 m), or more than 1 m from odometry; accept the rest with
distance-scaled standard deviations (PhotonVision's example). Camera mounts are FRC-2026's placeholders, except the
pitch: FRC-2026's +15° tilts a camera down in WPILib's convention, and the cameras tilt up, so it's −15°. The 2026
tag layout is in `telem/fieldLayouts/` (robotpy 2027 has no `AprilTagFieldLayout` yet).

The vision sim publishes tags, cameras (`horizontal_fov_deg`, `max_range`) and visible tags under `sim/vision/`.

## Robot-code fixes the sim found

Driving the simulated robot into walls turned up real bugs:

- **`optimize()` and `cosine_scale()` results were discarded.** In robotpy 2027 they return a new value instead of
  changing it in place. When the stick reversed, the modules swung 180° at full speed instead of reversing the wheels,
  pushing the robot about 0.4 m sideways.
- **Odometry drove through walls.** Wheels slipping against a wall carried the estimate through it. Odometry now
  takes the field geometry and, after each update and each vision measurement, pulls the estimate back inside, only
  perpendicular to the wall touched. It's applied as a very trusted measurement, not `reset_pose()`, which would throw
  away the pose history that vision latency compensation needs.
- **Late vision frames erased newer ones.** WPILib's pose estimator drops every measurement newer than one it's given.
  Odometry now keeps the last 1.5 s of accepted measurements and re-adds the newer ones after a late frame, matching
  capture order (`REORDER_VISION`, published as `vision_reorders`).
- Also: the inverted rotation stick, field-oriented driving relative to the alliance (stick up drives away from your
  own driver station), robot-oriented driving while holding the left bumper, Menu (Start) to reset the heading toward
  downfield, and `NetworkTablesMixin.log` struct arrays.

## Measuring it: the wall test (`tools/wallTest.py`)

Runs the robot program in-process, in real time, and drives a fixed script with a simulated Xbox controller: free
driving, wall rams, a wall slide and a corner spin. It reports odometry error against the true pose per move.
NetworkTables stays local to the process, so a running sim or SimBot isn't disturbed.

```sh
uv run python tools/wallTest.py              # with simulated vision
uv run python tools/wallTest.py --no-vision  # odometry alone
uv run python tools/wallTest.py --no-reorder # let late vision frames erase newer ones
uv run python tools/wallTest.py --csv run.csv
```

It has to run in real time: the NavX driver reads its sim device on its own clock, so fast-forwarded sim time makes
the gyro lag (and read as 0°).

RMS odometry error over the whole run, as each change landed:

| Change | Without vision | With vision |
| --- | --- | --- |
| First collision model (wheels drive the pose) | 4.83 m | 1.05 m |
| Traction model (slip shows up as error) | 3.25 m | 0.18 m |
| Odometry kept inside the walls | 0.24 m | 0.06 m |

## Running it

```sh
uv run --with robotpy-halsim-ws==<robotpy version> robotpy --main src/robot.py sim --nogui --ws-server
uv run pytest
```

Pin `robotpy-halsim-ws` to the project's robotpy version. SimBot launches this for you and adds its own sim
extension for pausing, stepping and slow motion.

## Status and what's next

- **Where it is:** branch `sim-swerve-physics`. `origin` is at "a robot blocked just short of an obstacle reports
  touching it"; the last two commits (publishing the modules' measured positions, and colliding as bumpers plus
  intake) are local only.
- **The team's drivetrain:** `epc-random-testing` is the team's own swerve code and conflicts with this branch in
  `swerveDrive.py`, `robot.py` and `subsystemManager.py`. The plan is to help fix theirs first (its four module
  translations are all `(d, d)` and need signs; it discards `optimize()`'s result too), then port the sim onto their
  structure rather than merge this drivetrain over it.
- **Placeholders:** robot mass and inertia, friction, gearing and wheel size (FRC-2026's), camera mounts and lenses,
  vision noise (to compare with real logs).
- **Not modeled yet:** gravity along slopes, battery voltage sag (`BatterySim` from the motor currents), game pieces,
  and the intake's own motion (its angle is set from outside).
- **For SimBot's camera view cones:** publish `vertical_fov_deg` and `robot_to_camera` per camera in
  `sim/vision/cameras` (SimBot #32).
- **Blocked upstream:** photonlibpy 2027.0.0a2 can't be imported with robotpy 2027.0.0a8, so the real `PhotonCamera`
  path is a TODO.
