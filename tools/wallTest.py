"""Repeatable wall test for the drivetrain sim: how far does odometry drift when the robot hits walls?

Runs the robot program in simulation (in this process, in real time), drives a fixed script of moves with a
simulated Xbox controller, and compares odometry with the simulated true pose. Prints a table per move and can
write every 20 ms sample to a CSV for comparing runs.

    uv run python tools/wallTest.py                  # with simulated vision
    uv run python tools/wallTest.py --no-vision      # odometry alone
    uv run python tools/wallTest.py --no-reorder     # let late vision frames erase newer ones
    uv run python tools/wallTest.py --csv run.csv

Real time matters: the NavX reads its simulated values on its own clock, so fast-forwarded sim time makes the
gyro lag. NetworkTables stays local to this process, so a running sim or SimBot isn't disturbed.
"""

import argparse
import csv
import math
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import hal  # noqa: E402
import ntcore  # noqa: E402
from wpilib.simulation import DriverStationSim, XboxControllerSim  # noqa: E402

import robot as robot_module  # noqa: E402
from telem.odometry import Odometry  # noqa: E402


@dataclass(frozen=True)
class Move:
    """Hold the sticks for a while. Field-relative: left stick up (-y) drives away from the blue wall."""

    name: str
    seconds: float
    left_x: float = 0.0
    left_y: float = 0.0
    right_x: float = 0.0


# Starts at (0.43, 0.43), the bottom-left corner, facing the red wall
MOVES = (
    Move("free drive out", 1.5, left_y=-1.0),
    Move("free drive left", 1.2, left_x=-1.0),
    Move("free turn", 1.0, right_x=1.0),
    Move("settle", 0.5),
    Move("ram blue wall", 2.5, left_y=1.0),
    Move("back off", 0.7, left_y=-1.0),
    Move("settle", 1.0),
    Move("into bottom wall", 2.0, left_x=1.0),
    Move("slide along bottom wall", 2.0, left_x=1.0, left_y=-1.0),
    Move("into corner", 2.0, left_x=1.0, left_y=1.0),
    Move("spin in corner", 2.0, left_x=1.0, left_y=1.0, right_x=1.0),
    Move("drive out of corner", 1.0, left_x=-1.0, left_y=-1.0),
    Move("settle", 1.5),
)


@dataclass
class Sample:
    t: float
    move_index: int
    move: str
    true_x: float
    true_y: float
    true_heading: float
    odom_x: float
    odom_y: float
    odom_heading: float
    contacts: str
    vision_accepted: int

    @property
    def error(self) -> float:
        return math.hypot(self.true_x - self.odom_x, self.true_y - self.odom_y)

    @property
    def heading_error(self) -> float:
        return abs((self.true_heading - self.odom_heading + 180) % 360 - 180)


def run(use_vision: bool, reorder: bool) -> tuple[list[Sample], str]:
    Odometry.REORDER_VISION = reorder
    bot = robot_module.Robot()
    inst = ntcore.NetworkTableInstance.get_default()
    inst.stop_server()  # keep NetworkTables local to this process
    if not use_vision:
        bot.vision_sim = None
    threading.Thread(target=bot.start_competition, daemon=True).start()
    time.sleep(1.0)

    drive_sim = bot.swerve_drive_sim
    manager = bot.subsystem_manager
    assert drive_sim is not None, "the wall test needs the drivetrain sim"
    # Start with odometry matching the true pose, so only drift from the moves is measured
    manager.odometry.reset_pose(drive_sim.get_pose())

    xbox = XboxControllerSim(0)
    # The moves are written for blue: stick up drives away from the blue wall
    DriverStationSim.set_alliance_station_id(hal.AllianceStationID.BLUE_1)
    DriverStationSim.set_ds_attached(True)
    DriverStationSim.set_robot_mode(hal.RobotMode.TELEOPERATED)
    DriverStationSim.set_enabled(True)
    DriverStationSim.notify_new_data()

    samples: list[Sample] = []
    start = time.monotonic()
    for move_index, move in enumerate(MOVES):
        xbox.set_left_x(move.left_x)
        xbox.set_left_y(move.left_y)
        xbox.set_right_x(move.right_x)
        DriverStationSim.notify_new_data()
        end = time.monotonic() + move.seconds
        while time.monotonic() < end:
            true_pose = drive_sim.get_pose()
            odom = manager.odometry.get_pose()
            samples.append(
                Sample(
                    t=time.monotonic() - start,
                    move_index=move_index,
                    move=move.name,
                    true_x=true_pose.x,
                    true_y=true_pose.y,
                    true_heading=true_pose.rotation().degrees(),
                    odom_x=odom.x,
                    odom_y=odom.y,
                    odom_heading=odom.rotation().degrees(),
                    contacts="; ".join(drive_sim.get_contacts()),
                    vision_accepted=manager.vision._accepted,  # noqa: SLF001
                )
            )
            time.sleep(0.02)

    DriverStationSim.set_enabled(False)
    DriverStationSim.notify_new_data()
    time.sleep(0.2)
    ordering = ""
    if bot.vision_sim is not None:
        ordering = (
            f"vision frames that arrived after a newer one: {bot.vision_sim.get_out_of_order_count()}, "
            f"put back in order by odometry: {manager.odometry._vision_reorders}"  # noqa: SLF001
        )
    return samples, ordering


def report(
    samples: list[Sample], use_vision: bool, reorder: bool, ordering: str
) -> None:
    print(
        f"\nWall test, vision {'on' if use_vision else 'off'}{'' if reorder else ', no reordering'}"
    )
    print(
        f"{'move':26s} {'error at end':>12s} {'max error':>10s} {'heading err':>11s} {'vision est.':>11s}  touching"
    )
    for move_index, move in enumerate(MOVES):
        move_samples = [s for s in samples if s.move_index == move_index]
        if not move_samples:
            continue
        last = move_samples[-1]
        touching = sorted({c for s in move_samples for c in s.contacts.split("; ") if s.contacts})
        print(
            f"{move.name:26s} {last.error:10.2f} m {max(s.error for s in move_samples):8.2f} m"
            f" {last.heading_error:9.1f}°  {last.vision_accepted - move_samples[0].vision_accepted:9d}"
            f"   {', '.join(touching) or '—'}"
        )
    errors = [s.error for s in samples]
    rms = math.sqrt(sum(e * e for e in errors) / len(errors))
    print(
        f"{'whole run':26s} {errors[-1]:10.2f} m {max(errors):8.2f} m   RMS {rms:.2f} m over {samples[-1].t:.0f} s"
    )
    if ordering:
        print(ordering)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument(
        "--no-vision", action="store_true", help="turn off simulated vision"
    )
    parser.add_argument(
        "--no-reorder",
        action="store_true",
        help="let late vision frames erase newer ones",
    )
    parser.add_argument("--csv", type=Path, help="write every sample to this CSV file")
    args = parser.parse_args()

    samples, ordering = run(use_vision=not args.no_vision, reorder=not args.no_reorder)
    report(
        samples,
        use_vision=not args.no_vision,
        reorder=not args.no_reorder,
        ordering=ordering,
    )
    if args.csv:
        with args.csv.open("w", newline="") as file:
            writer = csv.writer(file)
            fields = list(Sample.__dataclass_fields__)
            writer.writerow([*fields, "error", "heading_error"])
            for s in samples:
                writer.writerow([
                    *(getattr(s, f) for f in fields),
                    round(s.error, 4),
                    round(s.heading_error, 2),
                ])
        print(f"wrote {len(samples)} samples to {args.csv}")


if __name__ == "__main__":
    main()
