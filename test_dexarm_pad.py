import unittest
from collections import deque
from dexarm_pad import (DEFAULT_LEVEL, MOUNTS, SPEED_LEVELS, change_level, DexArm, Position, Settings, Trigger, operator_matrix,
                        rotated, stick_motion, transform, xyz)


class ScriptedSerial:
    def __init__(self, exchanges):
        self.exchanges = deque(exchanges)
        self.lines = deque()

    def write(self, data):
        command, reply = self.exchanges.popleft()
        assert data.decode("ascii").strip() == command, data
        self.lines.extend((line + "\n").encode() for line in reply)

    def readline(self):
        return self.lines.popleft()


class DriverTests(unittest.TestCase):
    def test_encoder_sample_and_completed_move(self):
        port = ScriptedSerial([
            ("M114", ["X:2.00 Y:300.00 Z:0.50 Count X:22 Y:471 Z:98", "ok"]),
            ("G1 X2.0500 Y300.0000 Z0.5000 F60.00", ["ok"]),
            ("M400", ["ok"]),
            ("M895", ["X:2.04 Y:299.99 Z:0.51", "ok"]),
        ])
        arm = DexArm(port)
        arm.jog(Position(.05, 0, 0), 60)
        self.assertEqual(arm.position(), (2.04, 299.99, .51))
        self.assertFalse(port.exchanges)

    def test_queued_jog_skips_m400_until_settle(self):
        port = ScriptedSerial([
            ("M114", ["X:0.00 Y:300.00 Z:0.00", "ok"]),
            ("G1 X0.5000 Y300.0000 Z0.0000 F600.00", ["ok"]),
            ("M400", ["ok"]),
        ])
        arm = DexArm(port)
        arm.jog(Position(.5, 0, 0), 600, wait=False)
        self.assertAlmostEqual(arm.backlog(), 0.05, delta=0.01)
        self.assertEqual(len(port.exchanges), 1)  # M400 not sent yet.
        arm.settle()
        self.assertEqual(arm.backlog(), 0)
        self.assertFalse(port.exchanges)

    def test_acceleration_read_and_set(self):
        port = ScriptedSerial([
            ("M503", ["echo:  M204 P60.00 R40.00 T60.00", "ok"]),
            ("M204 P400.00 T400.00", ["ok"]),
            ("M204 P60.00 R40.00 T60.00", ["ok"]),
        ])
        arm = DexArm(port)
        saved = arm.acceleration()
        self.assertEqual(saved, (60, 40, 60))
        arm.set_acceleration(400, 400)
        arm.set_acceleration(saved[0], saved[2], saved[1])
        self.assertFalse(port.exchanges)

    def test_speed_levels_clamp(self):
        self.assertEqual(SPEED_LEVELS[DEFAULT_LEVEL][1], 1.0)
        self.assertEqual(change_level(DEFAULT_LEVEL, -1), 0)
        self.assertEqual(change_level(0, -1), 0)
        self.assertEqual(change_level(len(SPEED_LEVELS) - 1, +1), len(SPEED_LEVELS) - 1)

    def test_m114_fallback_without_m895(self):
        port = ScriptedSerial([
            ("M895", ['echo:Unknown command: "M895"', "ok"]),
            ("M114", ["X:0.00 Y:300.00 Z:0.00 E:0.00 Count A:0 B:0 C:0", "ok"]),
            ("M114", ["X:1.00 Y:300.00 Z:0.00 E:0.00 Count A:0 B:0 C:0", "ok"]),
        ])
        arm = DexArm(port)
        self.assertEqual(arm.position(), (0, 300, 0))
        self.assertEqual(arm.position(), (1, 300, 0))  # No M895 retry.
        self.assertFalse(port.exchanges)

    def test_fail_closed_on_bad_sample(self):
        for reply in (["echo:Unknown command: M895", "ok"], ["ok"]):
            port = ScriptedSerial([("M895", reply), ("M114", ["ok"])])
            with self.assertRaises((RuntimeError, ValueError)):
                DexArm(port).position()
        with self.assertRaises(ValueError):
            xyz("X:1 Y:nan Z:4")

    def test_trigger_does_not_repeat_when_held(self):
        trigger = Trigger()
        pressures = (0, .61, .9, .55, .65, .29, .58, .85)
        self.assertEqual([i for i, v in enumerate(pressures) if trigger.pressed(v)], [1, 7])

    def test_axes_and_overlap(self):
        cfg = Settings(speed_xy=1, speed_z=1)
        self.assertEqual(stick_motion((100, 0, -32768, 0), cfg, 1), (-1, 0, 0))
        self.assertEqual(stick_motion((0, -32768, 0, -32768), cfg, 1), (0, 1, 1))
        self.assertEqual(stick_motion((300, -90, -12, 128), cfg, 1), (0, 0, 0))
        self.assertAlmostEqual(rotated(Position(1, 0, 0), 90).y, 1)

    def test_mount_matrices(self):
        right, forward, up = Position(1, 0, 0), Position(0, 1, 0), Position(0, 0, 1)
        expected = {  # (operator right, operator forward) in arm coordinates
            "behind": ((1, 0, 0), (0, 1, 0)),
            "facing": ((-1, 0, 0), (0, -1, 0)),  # Verified on hardware.
            "left": ((0, 1, 0), (-1, 0, 0)),
            "right": ((0, -1, 0), (1, 0, 0)),
        }
        for mount, (r, f) in expected.items():
            m = operator_matrix(mount)
            self.assertEqual(transform(right, m), r, mount)
            self.assertEqual(transform(forward, m), f, mount)
            self.assertEqual(transform(up, m), (0, 0, 1), mount)
        # Yaw composes after the mount and matches the legacy rotated().
        d = Position(.3, -.7, .2)
        for mount in MOUNTS:
            got = transform(d, Settings(mount=mount, yaw_deg=30).matrix)
            want = rotated(transform(d, MOUNTS[mount]), 30)
            for a, b in zip(got, want):
                self.assertAlmostEqual(a, b)
        with self.assertRaises(ValueError):
            Settings(mount="above")

    def test_invert_and_linear_response(self):
        m = Settings(mount="facing", invert_x=True).matrix
        self.assertEqual(transform(Position(1, 2, 3), m), (1, -2, 3))
        m = Settings(mount="facing", invert_y=True).matrix
        self.assertEqual(transform(Position(1, 2, 3), m), (-1, 2, 3))
        cfg = Settings(speed_xy=10, speed_z=10)
        half = 0.15 + 0.85 * 0.5  # Halfway between the dead zone and full push.
        self.assertAlmostEqual(stick_motion((half * 32767, 0, 0, 0), cfg, 1).x, 5, places=3)
