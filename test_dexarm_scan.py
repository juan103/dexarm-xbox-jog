import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

from dexarm_pad import DexArm, Position, SimArm
from dexarm_scan import HookError, ScanConfig, base_points, load_hook, plan, run_scan, script_hook
from test_dexarm_pad import ScriptedSerial

START, END = Position(0, 300, 0), Position(40, 300, 0)


class RecordingArm(SimArm):
    def __init__(self, at):
        super().__init__()
        self.pos = Position(*at)
        self.moves = []

    def move_to(self, target, feed_mm_min):
        self.moves.append((Position(*target), feed_mm_min))
        super().move_to(target, feed_mm_min)


class PlanTests(unittest.TestCase):
    def test_points_are_equally_spaced(self):
        xs = [p.x for p in base_points(START, END, ScanConfig(points=5))]
        self.assertEqual(xs, [0, 10, 20, 30, 40])
        xs = [p.x for p in base_points(START, END, ScanConfig(points=3, include_ends=False))]
        self.assertEqual(xs, [10, 20, 30])
        self.assertEqual(base_points(START, END, ScanConfig(points=1))[0].x, 20)

    def test_sloped_line_interpolates_height(self):
        mid = base_points(Position(0, 300, 0), Position(10, 320, 4), ScanConfig(points=3))[1]
        self.assertEqual(mid, (5, 310, 2))

    def test_heights_at_each_point(self):
        stops = [w for w in plan(START, END, ScanConfig(points=2, z_steps=3, z_step=1.5)) if w.kind == "measure"]
        self.assertEqual([(w.point_index, w.z_index, w.position.z) for w in stops],
                         [(0, 0, 0), (0, 1, 1.5), (0, 2, 3), (0, 3, 4.5),
                          (1, 0, 0), (1, 1, 1.5), (1, 2, 3), (1, 3, 4.5)])
        no_base = [w.z_index for w in plan(START, END, ScanConfig(points=1, z_steps=2, include_base=False))
                   if w.kind == "measure"]
        self.assertEqual(no_base, [1, 2])

    def test_never_moves_sideways_below_the_lifted_height(self):
        cfg = ScanConfig(points=4, z_steps=3, z_step=2, travel_lift=1)
        path = [w.position for w in plan(START, END, cfg)]
        for a, b in zip(path, path[1:]):
            if math.hypot(b.x - a.x, b.y - a.y) > 1e-9:  # Sideways move
                self.assertEqual(a.z, b.z)
                self.assertGreaterEqual(a.z, 3 * 2 + 1)

    def test_bad_settings_rejected(self):
        for bad in (dict(points=0), dict(z_steps=-1), dict(z_steps=0, include_base=False),
                    dict(speed_xy=0), dict(dwell_s=-1), dict(z_step=float("nan"))):
            with self.assertRaises(ValueError):
                ScanConfig(**bad)


class RunTests(unittest.TestCase):
    def test_hook_runs_at_every_stop_in_order_after_the_move(self):
        arm = RecordingArm(START)
        seen, waits = [], []

        def hook(step):
            self.assertEqual(arm.pos, step.target)  # The arm is already there and stays there.
            seen.append((step.number, step.point_index, step.z_index, step.position.z))

        cfg = ScanConfig(points=2, z_steps=2, z_step=1, dwell_s=0.5)
        records = run_scan(arm, START, END, cfg, hook, log=lambda *_: None, sleep=waits.append)
        self.assertEqual(seen, [(1, 0, 0, 0), (2, 0, 1, 1), (3, 0, 2, 2), (4, 1, 0, 0), (5, 1, 1, 1), (6, 1, 2, 2)])
        self.assertEqual(waits, [0.5] * 6)
        self.assertEqual(len(records), 6)
        self.assertEqual(records[-1]["total"], 6)

    def test_height_moves_use_z_speed_and_travel_uses_xy_speed(self):
        arm = RecordingArm(START)
        run_scan(arm, START, END, ScanConfig(points=2, z_steps=1, speed_xy=10, speed_z=2), log=lambda *_: None)
        previous = START
        for target, feed in arm.moves:
            sideways = math.hypot(target.x - previous.x, target.y - previous.y) > 1e-9
            self.assertEqual(feed, 600 if sideways else 120)
            previous = target

    def test_approach_lifts_before_travelling_to_the_first_point(self):
        arm = RecordingArm((100, 250, -5))
        run_scan(arm, START, END, ScanConfig(points=2, z_steps=1, travel_lift=3), log=lambda *_: None)
        self.assertEqual([m[0] for m in arm.moves[:3]], [(100, 250, 4), (0, 300, 4), (0, 300, 0)])

    def test_approach_from_end_never_travels_at_the_taught_height(self):
        arm = RecordingArm(END)  # Operator finished teaching at END; defaults, no travel_lift.
        run_scan(arm, START, END, ScanConfig(points=2, z_steps=3, z_step=1), log=lambda *_: None)
        self.assertEqual([m[0] for m in arm.moves[:3]], [(40, 300, 3), (0, 300, 3), (0, 300, 0)])

    def test_uphill_traverse_clears_the_destination_stack(self):
        path = [w.position for w in plan(Position(0, 300, 0), Position(40, 300, 10),
                                         ScanConfig(points=2, z_steps=3, z_step=1))]
        sideways = [a.z for a, b in zip(path, path[1:]) if math.hypot(b.x - a.x, b.y - a.y) > 1e-9]
        self.assertEqual(sideways, [13])

    def test_invalid_endpoint_is_rejected_before_any_motion(self):
        arm = RecordingArm(START)
        with self.assertRaises(ValueError):
            run_scan(arm, Position(0, 300, float("nan")), END, ScanConfig(points=1), log=lambda *_: None)
        self.assertEqual(arm.moves, [])
        with self.assertRaises(ValueError):
            SimArm().move_to((0, float("inf"), 0), 600)

    def test_records_are_delivered_as_they_happen_and_survive_a_failure(self):
        arm = RecordingArm(START)
        delivered = []

        def hook(step):
            if step.number == 3:
                raise RuntimeError("fault")

        with self.assertRaises(RuntimeError):
            run_scan(arm, START, END, ScanConfig(points=2, z_steps=1), hook, log=lambda *_: None,
                     on_record=delivered.append)
        self.assertEqual([r["number"] for r in delivered], [1, 2, 3])
        self.assertTrue(delivered[2]["failed"])
        self.assertNotIn("failed", delivered[1])

    def test_scan_waits_for_earlier_motion_before_starting(self):
        calls = []

        class BusyArm(RecordingArm):
            def settle(self):
                calls.append("settle")

            def position(self):
                calls.append("position")
                return super().position()

        run_scan(BusyArm(START), START, END, ScanConfig(points=1, z_steps=0), log=lambda *_: None)
        self.assertEqual(calls[:2], ["settle", "position"])

    def test_hook_failure_stops_the_scan_and_lifts(self):
        arm = RecordingArm(START)
        calls = []

        def hook(step):
            calls.append(step.number)
            if step.number == 2:
                raise RuntimeError("spectrometer fault")

        cfg = ScanConfig(points=3, z_steps=2, z_step=1, travel_lift=4)
        with self.assertRaises(RuntimeError):
            run_scan(arm, START, END, cfg, hook, log=lambda *_: None)
        self.assertEqual(calls, [1, 2])
        self.assertEqual(arm.pos, (0, 300, 2 + 4))  # Straight up from where it failed.

    def test_script_hook_gets_step_json_and_nonzero_exit_aborts(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder, "out.jsonl")
            script = Path(folder, "hook.py")
            script.write_text(
                "import json, os, sys\n"
                "step = json.loads(sys.argv[1])\n"
                "assert json.loads(os.environ['DEXARM_STEP']) == step\n"
                f"open(r'{out}', 'a').write(json.dumps(step) + '\\n')\n"
                "sys.exit(3 if step['number'] == 3 else 0)\n")
            arm = RecordingArm(START)
            with self.assertRaises(HookError):
                run_scan(arm, START, END, ScanConfig(points=2, z_steps=1), load_hook(str(script)),
                         log=lambda *_: None)
            steps = [json.loads(line) for line in out.read_text().splitlines()]
            self.assertEqual([s["number"] for s in steps], [1, 2, 3])
            self.assertEqual(steps[1]["position"], [0, 300, 1])
            self.assertEqual(steps[2]["point_index"], 1)

    def test_load_hook_forms(self):
        self.assertIsNone(load_hook(None))
        self.assertIs(load_hook("math:sqrt"), math.sqrt)
        with self.assertRaises(FileNotFoundError):
            load_hook("missing_hook.py")
        self.assertTrue(callable(script_hook("anything.py", python=sys.executable)))


class DriverMoveTests(unittest.TestCase):
    def test_move_to_sends_absolute_move_and_waits(self):
        port = ScriptedSerial([
            ("G90", ["ok"]),  # Absolute mode is asserted on every move, never assumed.
            ("M114", ["X:0.00 Y:300.00 Z:0.00", "ok"]),
            ("G1 X10.0000 Y305.0000 Z2.5000 F600.00", ["ok"]),
            ("M400", ["ok"]),
        ])
        arm = DexArm(port)
        arm.move_to((10, 305, 2.5), 600)
        self.assertEqual(arm.last_target, (10, 305, 2.5))
        self.assertFalse(port.exchanges)
        with self.assertRaises(ValueError):
            arm.move_to((float("nan"), 0, 0), 600)

    def test_interrupted_command_is_finished_before_the_next_one(self):
        class InterruptingSerial(ScriptedSerial):
            def readline(self):
                item = self.lines.popleft()
                if isinstance(item, BaseException):
                    raise item
                return item

        port = InterruptingSerial([
            ("M400", []),
            ("M114", ["X:5.00 Y:300.00 Z:1.00", "ok"]),
        ])
        arm = DexArm(port)
        arm.position_cmd = "M114"
        port.lines.append(KeyboardInterrupt())  # Ctrl+C while waiting for the move to finish...
        with self.assertRaises(KeyboardInterrupt):
            arm.settle()
        self.assertEqual(arm.awaiting, "M400")
        port.lines.append(b"ok\n")              # ...whose "ok" arrives when the motion ends.
        self.assertEqual(arm.position(), (5, 300, 1))  # Not confused by the stale "ok".
        self.assertIsNone(arm.awaiting)
        self.assertFalse(port.exchanges)


if __name__ == "__main__":
    unittest.main()
