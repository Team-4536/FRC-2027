"""The 3D physics: the chassis is a rigid body in a MuJoCo model of the field, along with the game's pieces.

Used with `SIMBOT_PHYSICS=mujoco` in the environment, and needs SimBot's `simbot-physics` package: import this module
only then. Walls, elements and ramps are 3D collisions, and the robot tilts and climbs with gravity. The wheels are the
same model as in the flat physics, solved in the same 0.5 ms slices from the chassis's velocity at the start of each
5 ms MuJoCo step; MuJoCo applies the momentum they add as a force and torque over the step.
"""

import json
import os
from collections.abc import Sequence
from pathlib import Path

from ntcore import NetworkTableInstance
from simbot_physics import Game, Part, Robot, World
from wpimath import Pose2d, Pose3d, Quaternion, Rotation3d, Translation3d

from sim.chassisPhysics import ROBOT_MASS, ROBOT_MOI, ChassisPhysics
from sim.swerveDriveSim import SUBSTEP, SwerveDriveSim
from subsystems.swerveDrive import SwerveModule
from telem.fieldGeometry import FieldGeometry, RobotPart, read_field_file
from telem.networkTablesMixin import NetworkTablesMixin
from utils.units import seconds


class MujocoPhysics(NetworkTablesMixin, ChassisPhysics):
    """The chassis and the game pieces in a MuJoCo world.
    - Publishes `game_pieces` once (what each kind of piece is), and each loop where the pieces are and what each goal
      has scored. Resets the pieces when a viewer changes `pieces/reset`.
    """

    def __init__(
        self,
        drive: SwerveDriveSim,
        geometry: FieldGeometry,
        start: Pose2d,
        parts: Sequence[RobotPart],
        field_file: Path,
    ) -> None:
        super().__init__("sim", False, drive, geometry, start)
        self._world_parts = list(parts)
        # Next to what this logs: telemetry tables are published under /Telemetry in NetworkTables
        table = NetworkTableInstance.get_default().get_table(
            "/Telemetry/" + self._table.get_path().strip("/")
        )
        # A viewer's request to put the game pieces back where they start (SimBot's Reset Game Pieces): a counter, and
        # each changed value resets once, so a client resending its last value on reconnecting doesn't
        self._reset_pieces = table.get_integer_topic("pieces/reset").subscribe(0)
        self._last_reset = self._reset_pieces.get()
        self._world = self._make_world(field_file)
        # Out of anything the start overlaps
        clear, _ = geometry.resolve_parts(self.pose, parts)
        self._world.teleport(clear.x, clear.y, self.heading)
        self._read_world()

    def _make_world(self, field_file: Path) -> World:
        robot = Robot(
            mass=ROBOT_MASS,
            moi=ROBOT_MOI,
            wheels=self._drive.wheel_locations,
            wheel_radius=SwerveModule.WHEEL_DIAMETER / 2.0,
            parts=[
                Part(p.name, p.center, p.size, p.bottom, min(p.top, 3.0))
                for p in self._world_parts
            ],
        )
        # The game's pieces on the field (SIMBOT_GAME names another bundled game, or a game file)
        game = Game.load(os.environ.get("SIMBOT_GAME", "2026-rebuilt"))
        print(f"RobotSim: 3D physics (MuJoCo), {game.year} {game.name}")
        world = World(
            read_field_file(field_file),
            robot,
            start=(self.x, self.y, self.heading),
            game=game,
        )
        # For viewers: what each kind of piece is, and what's held off the field
        self.log(
            "game_pieces",
            json.dumps(
                {
                    "version": 1,
                    "game": f"{game.year} {game.name}",
                    "pieces": {
                        kind.name: {"shape": "sphere", "diameter": kind.diameter}
                        for kind in game.pieces.values()
                    },
                    "reserves": game.reserve_counts,
                    # Where pieces score (the field file's goals): their counts are `goals/counts`, in this order
                    "goals": [{"name": g.name, "alliance": g.alliance} for g in world.goals],
                }
            ),
            type_string="json",
        )
        return world

    def update(self, dt: seconds, parts: Sequence[RobotPart], on_blocks: bool) -> None:
        """Each MuJoCo step, the wheels push the chassis from where MuJoCo has it going."""
        reset = self._reset_pieces.get()
        if reset != self._last_reset:
            self._last_reset = reset
            self._world.reset_pieces()
        world = self._world
        self._move_parts(parts)
        slices = max(1, round(world.timestep / SUBSTEP))
        for _ in range(max(1, round(dt / world.timestep))):
            if on_blocks:
                # Lifted: the chassis stays where it is and the wheels spin free
                for _ in range(slices):
                    self._drive.step_in_air(world.timestep / slices)
                continue
            self.vx, self.vy, self.omega = world.velocity
            self.heading = world.heading
            # Each wheel grips as hard as it's pressed into the floor
            self._drive.set_loads(world.wheel_loads())
            before = (self.vx, self.vy, self.omega)
            for _ in range(slices):
                self._push_from_wheels(world.timestep / slices)
                self.heading += self.omega * (world.timestep / slices)
            # The momentum the wheels added over the step, applied by MuJoCo with the walls and ramps pushing back
            world.step(
                force=(
                    ROBOT_MASS * (self.vx - before[0]) / world.timestep,
                    ROBOT_MASS * (self.vy - before[1]) / world.timestep,
                ),
                torque=ROBOT_MOI * (self.omega - before[2]) / world.timestep,
            )
        if on_blocks:
            self.stop()
        else:
            self.vx, self.vy, self.omega = world.velocity
        self._read_world()

    def teleport(self, pose: Pose2d) -> None:
        self.stop()
        self._world.teleport(pose.x, pose.y, pose.rotation().radians())
        self._read_world()

    def publish(self) -> None:
        """Where each game piece is (`pieces/<kind>`, field meters, the middle of each), and how many each goal has
        scored (`goals/counts`, in `game_pieces`' goals order)."""
        for kind in self._world.game.pieces if self._world.game else ():
            self.log(
                f"pieces/{kind}",
                [Translation3d(x, y, z) for x, y, z in self._world.piece_positions(kind)],
                element_type=Translation3d,
            )
        if self._world.goals:
            self.log("goals/counts", [goal.count for goal in self._world.goals], element_type=int)

    def _move_parts(self, parts: Sequence[RobotPart]) -> None:
        """Parts that moved (the intake swinging) move in the world too."""
        for part, before in zip(parts, self._world_parts):
            if part != before:
                self._world.move_part(part.name, part.center, part.bottom)
        self._world_parts = list(parts)

    def _read_world(self) -> None:
        """The chassis's pose and contacts as MuJoCo has them."""
        (x, y, z), (w, qx, qy, qz) = self._world.pose
        self.x, self.y, self.heading = x, y, self._world.heading
        self.pose3d = Pose3d(Translation3d(x, y, z), Rotation3d(Quaternion(w, qx, qy, qz)))
        self.contacts = self._world.contacts()
        self.surfaces = self._find_surfaces()
