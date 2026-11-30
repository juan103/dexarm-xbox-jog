"""Teach a START and END point with the gamepad, then scan between them.

The arm visits equally spaced points on the line from START to END. At each
point it stops at a series of heights, and at every stop it runs your hook
(a Python script or function) and waits for it to finish before moving on.

Three independent parts, usable separately:
  plan()      pure math: START, END, ScanConfig -> list of waypoints
  run_scan()  walks the plan on any arm backend and calls the hook
  teach()     gamepad jog session; A saves START, B saves END

Command line:  teach | plan | run     (see README.md)
"""
import argparse
from contextlib import closing
from dataclasses import asdict, dataclass
import importlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from typing import Callable, NamedTuple, Optional

import dexarm_pad as pad
from dexarm_pad import Position

POINTS_FILE = Path(__file__).with_name("scan_points.json")


@dataclass(frozen=True)
class ScanConfig:
    points: int = 5             # stops along the START-END line
    z_steps: int = 3            # height steps at each point
    z_step: float = 1.0         # mm per height step; positive = up, negative = down
    include_ends: bool = True   # START and END are themselves points
    include_base: bool = True   # also stop at the taught height (z index 0)
    travel_lift: float = 0.0    # extra mm above the highest nearby stop while travelling
    dwell_s: float = 0.0        # settle time at each stop, before the hook runs
    speed_xy: float = 10.0      # mm/s for moves between points
    speed_z: float = 5.0        # mm/s for pure height moves

    def __post_init__(self):
        if self.points < 1 or self.z_steps < 0:
            raise ValueError("points must be >= 1 and z_steps >= 0.")
        if not self.include_base and self.z_steps == 0:
            raise ValueError("Nothing to do: no base stop and no z steps.")
        numbers = (self.z_step, self.travel_lift, self.dwell_s, self.speed_xy, self.speed_z)
        if not all(map(math.isfinite, numbers)):
            raise ValueError("Scan settings must be finite numbers.")
        if self.travel_lift < 0 or self.dwell_s < 0 or self.speed_xy <= 0 or self.speed_z <= 0:
            raise ValueError("travel_lift and dwell_s must be >= 0; speeds must be > 0.")


class Waypoint(NamedTuple):
    kind: str            # "measure" (stop, dwell, run hook) or "travel" (just move)
    position: Position
    point_index: int
    z_index: int


@dataclass(frozen=True)
class Step:
    """Everything a hook may need about the current stop."""
    number: int          # 1-based count of stops so far
    total: int           # total stops in the scan
    point_index: int     # 0-based index along the line
    points: int
    z_index: int         # 0 = taught height, 1.. = height steps
    z_levels: int        # stops per point
    target: Position     # where the arm was sent
    position: Position   # what the arm reports
    base: Position       # this point at the taught height

    def as_dict(self):
        return {key: list(value) if isinstance(value, tuple) else value
                for key, value in asdict(self).items()}


Hook = Callable[[Step], None]


class HookError(RuntimeError):
    pass


# ---------------------------------------------------------------- planning

def base_points(start, end, cfg):
    """Equally spaced points on the START-END line, at the taught heights."""
    start, end = Position(*map(float, start)), Position(*map(float, end))
    if not all(map(math.isfinite, (*start, *end))):
        raise ValueError(f"START and END must be finite numbers: {start}, {end}")
    if cfg.include_ends:
        fractions = [0.5] if cfg.points == 1 else [i / (cfg.points - 1) for i in range(cfg.points)]
    else:
        fractions = [(i + 1) / (cfg.points + 1) for i in range(cfg.points)]
    return [Position(*(a + (b - a) * t for a, b in zip(start, end))) for t in fractions]


def level_indices(cfg):
    return list(range(0 if cfg.include_base else 1, cfg.z_steps + 1))


def clearance_z(base, cfg):
    """Height that clears every stop at this point: its highest stop (or the base) plus travel_lift."""
    return max(base.z + k * cfg.z_step for k in (0, *level_indices(cfg))) + cfg.travel_lift


def plan(start, end, cfg):
    """Ordered waypoints. Between points the arm lifts, traverses level, then descends.

    Sideways moves happen only at or above the clearance height of BOTH the
    point being left and the point being approached.
    """
    bases = base_points(start, end, cfg)
    out = []
    for i, base in enumerate(bases):
        if i:
            travel_z = max(clearance_z(bases[i - 1], cfg), clearance_z(base, cfg))
            here = out[-1].position
            for target in (Position(here.x, here.y, travel_z), Position(base.x, base.y, travel_z)):
                if math.dist(target, out[-1].position) > 1e-9:
                    out.append(Waypoint("travel", target, i, -1))
        out.extend(Waypoint("measure", Position(base.x, base.y, base.z + k * cfg.z_step), i, k)
                   for k in level_indices(cfg))
    last = out[-1].position
    park = Position(last.x, last.y, clearance_z(bases[-1], cfg))
    if math.dist(park, last) > 1e-9:
        out.append(Waypoint("travel", park, len(bases) - 1, -1))
    return out


def describe(start, end, cfg):
    waypoints = plan(start, end, cfg)
    stops = [w for w in waypoints if w.kind == "measure"]
    first = base_points(start, end, cfg)[0]
    lines = [f"START {tuple(start)}  END {tuple(end)}",
             f"{cfg.points} points x {len(level_indices(cfg))} heights = {len(stops)} stops, "
             f"z step {cfg.z_step:+g} mm, dwell {cfg.dwell_s:g} s",
             f"  approach       lift straight up to Z >= {clearance_z(first, cfg):.3f}, travel level to "
             f"X {first.x:.3f} Y {first.y:.3f}, then descend"]
    for w in waypoints:
        tag = f"point {w.point_index + 1} z{w.z_index}" if w.kind == "measure" else "  travel"
        lines.append(f"  {tag:<14} X {w.position.x:9.3f}  Y {w.position.y:9.3f}  Z {w.position.z:8.3f}")
    return "\n".join(lines)


# ----------------------------------------------------------------- running

def _log(message):
    print(message, flush=True)  # Keep order with the hook script's own output.


def run_scan(arm, start, end, cfg, hook: Optional[Hook] = None, log=_log, sleep=time.sleep,
             on_record=None):
    """Walk the plan. At every stop: dwell, then call hook(step) and wait for it.

    If the hook raises, the arm errors, or Ctrl+C is pressed, the scan stops,
    the arm lifts straight up to the scan's highest height, and the error is
    re-raised. Returns one record per completed stop; on_record(record) is also
    called as each stop completes (and once for a failed stop), so a log
    survives an aborted scan.
    """
    waypoints = plan(start, end, cfg)  # Validates every coordinate before anything moves.
    bases = base_points(start, end, cfg)
    total = sum(w.kind == "measure" for w in waypoints)
    levels = len(level_indices(cfg))
    top_z = max(w.position.z for w in waypoints)
    pad.settle(arm)  # Start from rest: a reported position alone does not prove motion has ended.
    here = Position(*arm.position())

    def go(target):
        nonlocal here
        if math.dist(target, here) < 1e-6:
            return
        pure_z = math.hypot(target.x - here.x, target.y - here.y) < 1e-6
        arm.move_to(target, (cfg.speed_z if pure_z else cfg.speed_xy) * 60)
        here = target

    records = []
    try:
        # Approach: lift where the arm is to clear the whole first point, traverse
        # level, then descend. Never sideways at the taught height.
        first = waypoints[0].position
        safe_z = max(here.z, clearance_z(bases[0], cfg))
        go(Position(here.x, here.y, safe_z))
        go(Position(first.x, first.y, safe_z))
        for waypoint in waypoints:
            go(waypoint.position)
            if waypoint.kind != "measure":
                continue
            if cfg.dwell_s:
                sleep(cfg.dwell_s)
            step = Step(len(records) + 1, total, waypoint.point_index, cfg.points, waypoint.z_index,
                        levels, waypoint.position, Position(*arm.position()), bases[waypoint.point_index])
            log(f"[{step.number}/{total}] point {step.point_index + 1}/{cfg.points} z{step.z_index}  "
                f"X {step.position.x:.3f} Y {step.position.y:.3f} Z {step.position.z:.3f}")
            began = time.time()
            if hook:
                hook(step)
            records.append({**step.as_dict(), "time": began, "hook_seconds": round(time.time() - began, 3)})
            if on_record:
                on_record(records[-1])
    except BaseException as error:  # Includes Ctrl+C: leave the probe clear of the sample.
        log(f"Scan stopped at stop {len(records) + 1}/{total}: {error!r}. Lifting.")
        if on_record:
            try:
                on_record({"number": len(records) + 1, "total": total, "failed": True,
                           "error": repr(error), "time": time.time()})
            except Exception as record_error:
                log(f"Could not record the failure: {record_error!r}")
        try:
            # On the real arm this first waits for any interrupted move to finish.
            now = Position(*arm.position())
            if top_z > now.z:  # top_z already includes the travel clearance.
                arm.move_to(Position(now.x, now.y, top_z), cfg.speed_z * 60)
            log(f"Lifted to Z {max(top_z, now.z):.3f}.")
        except BaseException as lift_error:
            log(f"LIFT NOT CONFIRMED: {lift_error!r}. Check the arm before doing anything else.")
        raise
    return records


# ------------------------------------------------------------------- hooks

def script_hook(script, python=sys.executable, timeout=None):
    """Run `python script <step-json>` at each stop and wait. Non-zero exit aborts the scan.

    The step is passed as the first argument and in the DEXARM_STEP environment variable.
    The script runs unbuffered (-u) in the directory the scan was started from.
    """
    script = str(Path(script).resolve())

    def hook(step):
        payload = json.dumps(step.as_dict())
        done = subprocess.run([python, "-u", script, payload],
                              env={**os.environ, "DEXARM_STEP": payload}, timeout=timeout)
        if done.returncode:
            raise HookError(f"{script} exited with code {done.returncode} at stop {step.number}")
    return hook


def load_hook(spec, timeout=None):
    """'path/to/script.py' -> script hook; 'module:function' -> imported callable; None -> None."""
    if not spec:
        return None
    if spec.lower().endswith(".py") or Path(spec).is_file():
        if not Path(spec).is_file():
            raise FileNotFoundError(f"Hook script not found: {spec}")
        return script_hook(spec, timeout=timeout)
    module, _, function = spec.partition(":")
    if not function:
        raise ValueError("Hook must be a .py script or 'module:function'.")
    return getattr(importlib.import_module(module), function)


# ---------------------------------------------------------------- teaching

def load_points():
    try:
        data = json.loads(POINTS_FILE.read_text())
    except (OSError, ValueError):
        return {}
    return {name: Position(*data[name]) for name in ("start", "end")
            if isinstance(data.get(name), list) and len(data[name]) == 3}


def save_points(points):
    POINTS_FILE.write_text(json.dumps({name: list(p) for name, p in points.items()}, indent=2))


def teach(port=None, controller_index=0, settings=None, accel=400.0):
    """Jog with the gamepad. A saves START, B saves END (to scan_points.json). Esc ends."""
    points = load_points()
    settings = settings or pad.Settings(**pad.load_directions())

    def on_action(position, button):
        name = {"A": "start", "B": "end"}.get(button)
        if name is None:
            print(f"{button}: {tuple(position)} (A saves START, B saves END)", flush=True)
            return
        points[name] = Position(*position)
        save_points(points)
        print(f"{name.upper()} saved: {tuple(position)}", flush=True)

    print("Teach: jog to each place, press A for START and B for END, then Esc.")
    if port:
        pad.run_dexarm(port, on_action, controller_index=controller_index, settings=settings,
                       on_settings=pad.save_directions, accel=accel)
    else:
        pad.run_pad(pad.SimArm(), on_action, controller_index=controller_index, settings=settings,
                    on_settings=pad.save_directions)
    return points


# --------------------------------------------------------------------- CLI

def scan_config(args):
    return ScanConfig(args.points, args.z_steps, args.z_step, not args.no_ends, not args.no_base,
                      args.travel_lift, args.dwell, args.speed_xy, args.speed_z)


def taught_points(args):
    points = load_points()
    for name in ("start", "end"):
        given = getattr(args, name)
        if given:
            points[name] = Position(*given)
    if "start" not in points or "end" not in points:
        raise SystemExit("No START/END yet. Run `teach` first, or pass --start X Y Z --end X Y Z.")
    return points["start"], points["end"]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)

    t = commands.add_parser("teach", help="jog with the gamepad; A saves START, B saves END")
    t.add_argument("--port", help="DexArm serial port. Omit to simulate the arm.")
    t.add_argument("--controller", type=int, default=0)

    shared = argparse.ArgumentParser(add_help=False)
    shared.add_argument("--points", type=int, default=5, help="stops along the line (default 5)")
    shared.add_argument("--z-steps", type=int, default=3, help="height steps at each point (default 3)")
    shared.add_argument("--z-step", type=float, default=1.0, help="mm per height step, negative = down (default 1)")
    shared.add_argument("--no-ends", action="store_true", help="only points strictly between START and END")
    shared.add_argument("--no-base", action="store_true", help="do not stop at the taught height itself")
    shared.add_argument("--travel-lift", type=float, default=0.0, help="extra mm of clearance while travelling")
    shared.add_argument("--dwell", type=float, default=0.0, help="seconds to wait at each stop before the hook")
    shared.add_argument("--speed-xy", type=float, default=10.0, help="mm/s between points")
    shared.add_argument("--speed-z", type=float, default=5.0, help="mm/s for height moves")
    shared.add_argument("--start", type=float, nargs=3, metavar=("X", "Y", "Z"), help="override saved START")
    shared.add_argument("--end", type=float, nargs=3, metavar=("X", "Y", "Z"), help="override saved END")

    commands.add_parser("plan", parents=[shared], help="print the path without moving anything")

    r = commands.add_parser("run", parents=[shared], help="run the scan")
    r.add_argument("--port", help="DexArm serial port. Omit to run on the simulated arm.")
    r.add_argument("--hook", help="script.py or module:function to run at every stop")
    r.add_argument("--hook-timeout", type=float, help="abort if a hook script runs longer than this many seconds")
    r.add_argument("--home", action="store_true", help="home the arm first (needed after a power cycle)")
    r.add_argument("--yes", action="store_true", help="do not ask for confirmation on the real arm")
    r.add_argument("--log", help="write one JSON line per completed stop to this file")

    args = parser.parse_args(argv)
    try:
        _run_command(args)
    except HookError as error:
        raise SystemExit(f"Scan aborted by the hook: {error}")
    except KeyboardInterrupt:
        raise SystemExit("Scan aborted with Ctrl+C.")


def _run_command(args):
    if args.command == "teach":
        teach(args.port, args.controller)
        return

    cfg = scan_config(args)
    start, end = taught_points(args)
    print(describe(start, end, cfg))
    if args.command == "plan":
        return

    hook = load_hook(args.hook, args.hook_timeout)

    def write_record(record):  # Appended and flushed per stop, so an aborted scan keeps its log.
        with open(args.log, "a", encoding="utf-8") as handle:
            handle.write(json.dumps(record) + "\n")

    on_record = write_record if args.log else None
    if not args.port:
        print("\nSimulated arm (no --port).")
        arm = pad.SimArm()
        arm.pos = Position(*start)
        records = run_scan(arm, start, end, cfg, hook, on_record=on_record)
    else:
        import serial
        if not args.home:
            print("\nNot homing: this is only valid if the arm has stayed powered since `teach`.")
        if not args.yes:
            input("Clear the path. Press Enter to start the scan, Ctrl+C to cancel. ")
        with closing(serial.Serial(args.port, 115200, timeout=0.12, write_timeout=1)) as stream:
            time.sleep(1.5)
            stream.reset_input_buffer()
            arm = pad.DexArm(stream)
            if args.home:
                arm.home()
            records = run_scan(arm, start, end, cfg, hook, on_record=on_record)
    print(f"Scan complete: {len(records)} stops.")


if __name__ == "__main__":
    main()
