"""Xbox 360 Cartesian jog control and position-first button events for Rotrics DexArm.

Import run_pad(arm, on_action) with an initialized backend, or run this file.
Positions are immutable (x, y, z) tuples in millimetres. See README.md.
"""
import argparse
from contextlib import closing
from dataclasses import dataclass, replace
import json
from pathlib import Path
import math
import re
import time
from typing import Callable, NamedTuple, Protocol


class Position(NamedTuple):
    x: float
    y: float
    z: float


class Arm(Protocol):
    def position(self) -> Position: ...
    def jog(self, delta: Position, feed_mm_min: float) -> None: ...


ActionHandler = Callable[[Position, str], None]
Matrix = tuple[tuple[float, float, float], ...]

# Operator frame -> arm frame. Operator frame: +x = operator's right,
# +y = away from the operator, +z = up. Arm frame (DexArm): +Y = direction the
# arm reaches from its base, +X = right when standing behind the base, +Z = up.
# Each matrix's columns are the operator axes expressed in arm coordinates.
# "facing" was verified on a DexArm: stick up = -Y, stick right = -X.
MOUNTS: dict[str, Matrix] = {
    # Operator stands behind the base, looking where the arm reaches.
    "behind": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    # Arm faces the operator: their forward is arm -Y, their right is arm -X.
    "facing": ((-1, 0, 0), (0, -1, 0), (0, 0, 1)),
    # Base on the operator's left, reaching to their right: right = +Y, forward = -X.
    "left": ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
    # Base on the operator's right, reaching to their left: right = -Y, forward = +X.
    "right": ((0, 1, 0), (-1, 0, 0), (0, 0, 1)),
}


def matmul(a: Matrix, b: Matrix) -> Matrix:
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
                 for i in range(3))


def yaw_matrix(degrees: float) -> Matrix:
    angle = math.radians(degrees)
    c, s = math.cos(angle), math.sin(angle)
    return ((c, -s, 0), (s, c, 0), (0, 0, 1))


def operator_matrix(mount: str = "behind", yaw_deg: float = 0.0) -> Matrix:
    """Matrix mapping operator-frame jogs to arm-frame jogs: R_yaw @ M_mount."""
    if mount not in MOUNTS:
        raise ValueError(f"Unknown mount {mount!r}. Choose from {', '.join(MOUNTS)}.")
    return matmul(yaw_matrix(yaw_deg), MOUNTS[mount])


def transform(delta: Position, matrix: Matrix) -> Position:
    return Position(*(sum(row[k] * delta[k] for k in range(3)) for row in matrix))


@dataclass(frozen=True)
class Settings:
    step_xy: float = 0.05
    step_z: float = 0.05
    speed_xy: float = 15.0
    speed_z: float = 8.0
    yaw_deg: float = 0.0
    mount: str = "behind"
    invert_x: bool = False
    invert_y: bool = False

    def __post_init__(self):
        for value in (self.step_xy, self.step_z, self.speed_xy, self.speed_z):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Steps and speeds must be finite and positive.")
        if not math.isfinite(self.yaw_deg):
            raise ValueError("Yaw must be finite.")
        operator_matrix(self.mount, self.yaw_deg)  # Validate the mount name.

    @property
    def matrix(self) -> Matrix:
        # Flips act on the operator's own axes, before the mount and yaw.
        flip = ((-1 if self.invert_x else 1, 0, 0), (0, -1 if self.invert_y else 1, 0), (0, 0, 1))
        return matmul(operator_matrix(self.mount, self.yaw_deg), flip)


def xyz(text):
    number = r"([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)"
    match = re.search(r"(?:^|\s)X:\s*" + number + r"\s+Y:\s*" + number +
                      r"\s+Z:\s*" + number, text, re.MULTILINE | re.IGNORECASE)
    if not match:
        raise ValueError(f"Missing XYZ in firmware response: {text!r}")
    result = Position(*map(float, match.groups()))
    if not all(map(math.isfinite, result)):
        raise ValueError(f"Invalid XYZ: {result}")
    return result


class DexArm:
    def __init__(self, stream):
        self.stream = stream
        self.last_target = None
        self.position_cmd = "M895"
        self.busy_until = 0.0
        self.awaiting = None  # Command whose "ok" has not been read yet (interrupted or timed out).
        self._partial = bytearray()

    def _messages(self, limit):
        """Yield complete, non-empty reply lines until limit[0] (a mutable deadline)."""
        while time.monotonic() < limit[0]:
            self._partial.extend(self.stream.readline())
            if not self._partial.endswith(b"\n"):
                continue
            msg = self._partial.decode("ascii", errors="replace").strip()
            self._partial.clear()
            if msg:
                yield msg

    def _finish_pending(self, timeout=60):
        """Consume the reply of a command that was interrupted (Ctrl+C) or timed out.

        Its "ok" would otherwise be read as the answer to the next command. For
        M400 this also means waiting until the interrupted motion has finished.
        """
        pending = self.awaiting
        for msg in self._messages([time.monotonic() + timeout]):
            lower = msg.lower()
            if lower == "ok" or lower.startswith("ok ") or lower == "start":
                self.awaiting = None
                return
        raise TimeoutError(f"{pending} never completed; the serial link is out of step. "
                           "Do not trust further motion: power-cycle the arm.")

    def command(self, line, timeout=4):
        if self.awaiting:
            self._finish_pending()
        self.awaiting = line
        self.stream.write((line + "\n").encode("ascii"))
        limit = [time.monotonic() + timeout]
        reply = []
        failure = None
        for msg in self._messages(limit):
            lower = msg.lower()
            if lower == "start":  # Controller reset: no "ok" will follow.
                self.awaiting = None
                raise RuntimeError(f"{line}: {msg}")
            if failure is None and any(word in lower for word in (
                    "error", "unknown command", "unreachable", "out of range", "out of reach",
                    "resend", "beyond limit", "halted")):
                # Keep reading so the trailing "ok" is not taken as the next reply.
                failure = RuntimeError(f"{line}: {msg}")
                limit[0] = min(limit[0], time.monotonic() + 0.5)
                continue
            if lower == "ok" or lower.startswith("ok "):
                self.awaiting = None
                if failure:
                    raise failure
                return "\n".join(reply)
            reply.append(msg)
        if failure:
            raise failure
        raise TimeoutError(f"{line}: no completion reply. Received {reply!r}")

    def home(self):
        self.command("M1112", timeout=45)
        self.command("M400", timeout=45)
        self.command("G90")
        self.last_target = None
        self.position()  # Verify encoder reporting before permitting any jogs.

    def acceleration(self):
        """Current M204 (print, retract, travel) accelerations in mm/s^2, from M503."""
        match = re.search(r"M204\s+P([\d.]+)\s+R([\d.]+)\s+T([\d.]+)", self.command("M503"))
        if not match:
            raise ValueError("Could not read M204 acceleration from M503.")
        return tuple(map(float, match.groups()))

    def set_acceleration(self, print_accel, travel_accel, retract_accel=None):
        """Change acceleration in RAM only (never M500), so a power cycle restores it."""
        retract = "" if retract_accel is None else f" R{retract_accel:.2f}"
        self.command(f"M204 P{print_accel:.2f}{retract} T{travel_accel:.2f}")

    def position(self):
        if self.position_cmd == "M895":
            try:
                return xyz(self.command("M895"))
            except RuntimeError as e:
                if "unknown command" not in str(e).lower():
                    raise
                # Older firmware (e.g. V2.1.x) lacks M895. Fall back to the
                # controller's logical position, which is not encoder-measured.
                self.position_cmd = "M114"
                print("Firmware has no M895; reporting commanded M114 positions "
                      "instead of encoder readings.", flush=True)
        return xyz(self.command(self.position_cmd))

    def jog(self, delta, feed_mm_min, wait=True):
        """Move by delta. wait=False only queues the move (for streamed stick
        motion); the caller paces with backlog() and calls settle() to stop."""
        # M114 uses the same logical frame as G1. Encoder noise from M895 must
        # not be added to each subsequent motion target.
        current = xyz(self.command("M114"))
        if self.last_target is not None:
            # M114 typically reports hundredths. Preserve fractional increments
            # without integrating an unreachable or externally changed target.
            if max(abs(a - b) for a, b in zip(self.last_target, current)) > 0.011:
                raise RuntimeError(f"Controller position {current} diverged from target {self.last_target}.")
            current = self.last_target
        target = Position(*(round(a + b, 4) for a, b in zip(current, delta)))
        self.command(f"G1 X{target.x:.4f} Y{target.y:.4f} Z{target.z:.4f} F{feed_mm_min:.2f}")
        self.last_target = target
        if wait:
            self.settle()  # A G1 acknowledgement alone means queued.
        else:
            now = time.monotonic()
            self.busy_until = max(now, self.busy_until) + math.dist(delta, (0, 0, 0)) / (feed_mm_min / 60)

    def move_to(self, target, feed_mm_min):
        """Absolute move to target (x, y, z); blocks until the arm has stopped."""
        target = Position(*(round(float(v), 4) for v in target))
        if not all(map(math.isfinite, target)) or not (math.isfinite(feed_mm_min) and feed_mm_min > 0):
            raise ValueError(f"Invalid move: {target} at F{feed_mm_min}")
        self.command("G90")  # Never assume absolute mode: another program may have left G91.
        current = xyz(self.command("M114"))
        self.command(f"G1 X{target.x:.4f} Y{target.y:.4f} Z{target.z:.4f} F{feed_mm_min:.2f}")
        self.last_target = target
        # Allow for the whole move at the commanded speed, plus acceleration margin.
        self.settle(timeout=15 + 1.5 * math.dist(current, target) / (feed_mm_min / 60))

    def backlog(self):
        """Estimated seconds of queued motion not yet executed."""
        return max(0.0, self.busy_until - time.monotonic())

    def settle(self, timeout=15):
        """Block until every queued move has finished."""
        self.command("M400", timeout=timeout)
        self.busy_until = 0.0


class SimArm:
    def __init__(self):
        self.pos = Position(0.0, 300.0, 0.0)

    def position(self):
        return self.pos

    def jog(self, delta, feed_mm_min, wait=True):
        self.pos = Position(*(a + b for a, b in zip(self.pos, delta)))

    def move_to(self, target, feed_mm_min):
        target = Position(*(float(v) for v in target))
        if not all(map(math.isfinite, target)):  # Same rule as the real arm, so dry runs are honest.
            raise ValueError(f"Invalid move: {target}")
        self.pos = target

    def backlog(self):
        return 0.0

    def settle(self):
        pass


# Duration of one streamed stick segment. Measured on a DexArm (FW V2.1.11) at
# 5 mm/s: 0.03 s keeps full speed and stops ~140 ms after release; 0.05 s stops
# in ~200 ms; 0.02 s cannot keep up with the 50 Hz loop.
SEGMENT_S = 0.03

# Stick speed levels: (label, multiplier of speed_xy / speed_z). Back/Select
# steps down, Start steps up. D-pad and bumper steps are not affected.
# run_dexarm raises acceleration to 400 mm/s^2 for the session (measured: stop
# from 25 mm/s in ~140 ms vs ~560 ms at the firmware's 60), so MAX stops in a few mm.
SPEED_LEVELS = (("SLOW", 1 / 3), ("NORMAL", 1.0), ("FAST", 2.0), ("MAX", 3.0))
DEFAULT_LEVEL = 1


def change_level(level, step):
    return max(0, min(len(SPEED_LEVELS) - 1, level + step))


def backlog(arm):
    return arm.backlog() if hasattr(arm, "backlog") else 0.0


def settle(arm):
    if hasattr(arm, "settle"):
        arm.settle()


def jog_queued(arm, delta, feed_mm_min):
    """Queue a jog if the backend supports it; otherwise fall back to a blocking jog."""
    if hasattr(arm, "settle"):
        arm.jog(delta, feed_mm_min, wait=False)
    else:
        arm.jog(delta, feed_mm_min)


class Trigger:
    """One press at 60%, rearmed at or below 30%. Starts in the actual state."""
    def __init__(self, value=0):
        self.held = value > 0.30

    def pressed(self, value):
        if value <= 0.30:
            self.held = False
        if value >= 0.60 and not self.held:
            self.held = True
            return True
        return False


def shaped(raw):
    value = max(-1.0, min(1.0, raw / 32767))
    # Linear after a 15% dead zone: speed is proportional to stick push.
    magnitude = max(0.0, (abs(value) - 0.15) / 0.85)
    return math.copysign(magnitude, value)


def stick_motion(axes, cfg, dt):
    lx, ly, rx, ry = map(shaped, axes)
    x = lx if abs(lx) >= abs(rx) else rx
    # Normalize the XY diagonal. Stick-up is negative in SDL.
    scale = max(1.0, math.hypot(x, ly))
    return Position(x / scale * cfg.speed_xy * dt, -ly / scale * cfg.speed_xy * dt,
                    -ry * cfg.speed_z * dt)


def rotated(delta, degrees):
    angle = math.radians(degrees)
    c, s = math.cos(angle), math.sin(angle)
    return Position(c * delta.x - s * delta.y, s * delta.x + c * delta.y, delta.z)


def report(position, button):
    print(f"{position!r}, {button!r}", flush=True)


def run_pad(arm: Arm, on_action: ActionHandler = report, *, controller_index=0,
            settings=None, prepare=None, on_settings=None):
    """Own the SDL event loop on the main thread. Callback runs synchronously.

    Optional prepare() runs only after the operator presses H in the window.
    Without it, the caller supplies an already initialized arm. The X and Y
    keys flip left/right and forward/back live; on_settings(cfg) is then called
    with the new Settings, e.g. to save them.
    """
    import pygame as pg
    from pygame._sdl2 import controller as controllers

    cfg = settings or Settings()
    to_arm = cfg.matrix
    pg.display.init()
    pg.font.init()
    try:
        controllers.init()
        if not (0 <= controller_index < controllers.get_count()
                and controllers.is_controller(controller_index)):
            raise ValueError("No mapped gamepad at that index. Run with --list.")
        pad = controllers.Controller(controller_index)
        instance = pad.as_joystick().get_instance_id()
        screen = pg.display.set_mode((780, 145))
        pg.display.set_caption("Xbox probe jog")
        font = pg.font.Font(None, 23)
        axis_ids = (pg.CONTROLLER_AXIS_LEFTX, pg.CONTROLLER_AXIS_LEFTY,
                    pg.CONTROLLER_AXIS_RIGHTX, pg.CONTROLLER_AXIS_RIGHTY)
        trigger_names = {pg.CONTROLLER_AXIS_TRIGGERLEFT: "LT", pg.CONTROLLER_AXIS_TRIGGERRIGHT: "RT"}
        digital = {getattr(pg, "CONTROLLER_BUTTON_" + name): name for name in ("A", "B", "X", "Y")}
        speed_buttons = {pg.CONTROLLER_BUTTON_BACK: -1, pg.CONTROLLER_BUTTON_START: +1}
        level = DEFAULT_LEVEL
        steps = {
            pg.CONTROLLER_BUTTON_DPAD_LEFT: Position(-cfg.step_xy, 0, 0),
            pg.CONTROLLER_BUTTON_DPAD_RIGHT: Position(cfg.step_xy, 0, 0),
            pg.CONTROLLER_BUTTON_DPAD_UP: Position(0, cfg.step_xy, 0),
            pg.CONTROLLER_BUTTON_DPAD_DOWN: Position(0, -cfg.step_xy, 0),
            pg.CONTROLLER_BUTTON_LEFTSHOULDER: Position(0, 0, -cfg.step_z),
            pg.CONTROLLER_BUTTON_RIGHTSHOULDER: Position(0, 0, cfg.step_z),
        }
        triggers = {axis: Trigger() for axis in trigger_names}
        focused = True
        ready = prepare is None
        waiting_neutral = True
        clock = pg.time.Clock()
        status = "Controls waiting for neutral."
        streaming = False
        while True:
            events = pg.event.get()
            if not pad.attached() or any(e.type == pg.QUIT or
                    (e.type == pg.KEYDOWN and e.key == pg.K_ESCAPE) or
                    (e.type == pg.CONTROLLERDEVICEREMOVED and e.instance_id == instance)
                    for e in events):
                return
            for event in events:
                if event.type in (pg.WINDOWFOCUSLOST, pg.WINDOWFOCUSGAINED):
                    focused = event.type == pg.WINDOWFOCUSGAINED
                    waiting_neutral = True
                if not focused:
                    continue
                if not ready:
                    if event.type == pg.KEYDOWN and event.key == pg.K_h:
                        prepare()
                        pg.event.pump()
                        pg.event.clear((pg.CONTROLLERBUTTONDOWN, pg.CONTROLLERBUTTONUP,
                                        pg.CONTROLLERAXISMOTION))
                        ready = True
                        waiting_neutral = True
                        status = "Home complete."
                        break
                    continue
                if event.type == pg.KEYDOWN and event.key in (pg.K_x, pg.K_y):
                    # Live direction fix: X flips left/right, Y flips forward/back.
                    settle(arm)
                    streaming = False
                    field = "invert_x" if event.key == pg.K_x else "invert_y"
                    cfg = replace(cfg, **{field: not getattr(cfg, field)})
                    to_arm = cfg.matrix
                    waiting_neutral = True
                    if on_settings:
                        on_settings(cfg)
                    status = ("Flipped " + ("left/right" if field == "invert_x" else "forward/back")
                              + (" and saved." if on_settings else "."))
                    continue
                if waiting_neutral or getattr(event, "instance_id", None) != instance:
                    continue
                name = None
                if event.type == pg.CONTROLLERBUTTONDOWN:
                    if event.button in steps:
                        delta = transform(steps[event.button], to_arm)
                        speed = cfg.speed_z if delta.z else cfg.speed_xy
                        arm.jog(delta, speed * 60)  # Waits, so any stream has finished too.
                        streaming = False
                        status = f"Step (mm): {tuple(round(v, 4) for v in delta)}"
                    if event.button in speed_buttons:
                        level = change_level(level, speed_buttons[event.button])
                        label, scale = SPEED_LEVELS[level]
                        status = (f"Speed: {label}  (stick max {cfg.speed_xy * scale:g} mm/s XY, "
                                  f"{cfg.speed_z * scale:g} mm/s Z)")
                    name = digital.get(event.button)
                elif event.type == pg.CONTROLLERAXISMOTION and event.axis in triggers:
                    if triggers[event.axis].pressed(event.value / 32767):
                        name = trigger_names[event.axis]
                if name is not None:
                    if streaming:
                        settle(arm)  # Report where the arm stopped, not mid-stream.
                        streaming = False
                    pos = arm.position()
                    on_action(pos, name)
                    status = f"{name} at X {pos.x:.3f}   Y {pos.y:.3f}   Z {pos.z:.3f} mm"
            axes = [pad.get_axis(a) for a in axis_ids]
            if streaming and (not focused or waiting_neutral):
                settle(arm)
                streaming = False
            if focused and ready:
                if waiting_neutral:
                    neutral = (not any(shaped(v) for v in axes)
                               and not any(pad.get_button(b) for b in (*digital, *steps, *speed_buttons))
                               and all(pad.get_axis(a) / 32767 <= 0.30 for a in triggers))
                    if neutral:
                        for trigger in triggers.values():
                            trigger.pressed(0)
                        waiting_neutral = False
                else:
                    # Stream short fixed-duration segments, keeping at most about
                    # two queued, so the firmware blends them into continuous
                    # motion and stops within ~0.1 s plus deceleration on release.
                    # Scaling the segment distance (not its duration) scales the speed.
                    delta = transform(stick_motion(axes, cfg, SEGMENT_S * SPEED_LEVELS[level][1]), to_arm)
                    if any(abs(v) >= 0.0001 for v in delta):
                        if backlog(arm) < SEGMENT_S:
                            jog_queued(arm, delta, math.dist(delta, (0, 0, 0)) / SEGMENT_S * 60)
                            streaming = True
                    elif streaming:
                        settle(arm)
                        streaming = False
            screen.fill((22, 29, 33))
            state = "Jog enabled" if focused and not waiting_neutral else "Paused: focus window and release controls"
            if not ready:
                state = "Clear the HOMING path. Press H here to physically home the arm."
            for i, line in enumerate((f"{pad.name}   |   mount: {cfg.mount}, yaw {cfg.yaw_deg:g} deg"
                                      + ("  invert X" if cfg.invert_x else "") + ("  invert Y" if cfg.invert_y else "")
                                      + f"   |   speed: {SPEED_LEVELS[level][0]}", state,
                                      "Sticks XY/XZ | D-pad, LB/RB fine | Back slower, Start faster | keys X/Y flip | Esc quits",
                                      status)):
                screen.blit(font.render(line, True, (221, 233, 237)), (12, 10 + 32 * i))
            pg.display.flip()
            clock.tick(50)
    finally:
        pg.quit()


def run_dexarm(port, on_action: ActionHandler = report, *, controller_index=0, settings=None,
               on_settings=None, accel=400.0):
    """Connect a real arm and run the controller with your callback on the main thread.

    accel (mm/s^2) is applied after homing for this session only and the firmware's
    own value is restored on exit. None leaves the firmware setting untouched.
    """
    import serial
    print("Live DexArm. Clear the home path and select the pen-holder profile before use.")
    with closing(serial.Serial(port, 115200, timeout=0.12, write_timeout=1)) as stream:
        time.sleep(1.5)
        stream.reset_input_buffer()
        arm = DexArm(stream)
        original = arm.acceleration() if accel else None

        def prepare():
            arm.home()
            if accel:
                arm.set_acceleration(accel, accel)
                print(f"Acceleration {accel:g} mm/s^2 for this session "
                      f"(firmware value {original[2]:g} restored on exit).", flush=True)

        try:
            run_pad(arm, on_action, settings=settings, controller_index=controller_index,
                    prepare=prepare, on_settings=on_settings)
        finally:
            if original:
                try:
                    arm.set_acceleration(original[0], original[2], original[1])
                except Exception as e:  # Never mask the original error; a power cycle also restores it.
                    print(f"Could not restore acceleration ({e}); power-cycle the arm to reset it.")


DIRECTIONS_FILE = Path(__file__).with_name("dexarm_directions.json")


def load_directions():
    """Saved mount and flips from the X/Y keys; {} if none or unreadable."""
    try:
        data = json.loads(DIRECTIONS_FILE.read_text())
    except (OSError, ValueError):
        return {}
    keep = {k: data[k] for k in ("mount", "invert_x", "invert_y") if k in data}
    if keep.get("mount") not in (None, *MOUNTS):
        keep.pop("mount")
    return keep


def save_directions(cfg):
    DIRECTIONS_FILE.write_text(json.dumps(
        {"mount": cfg.mount, "invert_x": cfg.invert_x, "invert_y": cfg.invert_y}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="list controllers and serial ports")
    parser.add_argument("--port", help="DexArm serial port. Omit to simulate the arm.")
    parser.add_argument("--controller", type=int, default=0, help="SDL controller index")
    parser.add_argument("--step-xy", type=float, default=0.05, help="mm per D-pad press")
    parser.add_argument("--step-z", type=float, default=0.05, help="mm per bumper press")
    parser.add_argument("--speed-xy", type=float, default=15.0, help="XY stick speed at full push, mm/s")
    parser.add_argument("--speed-z", type=float, default=8.0, help="Z stick speed at full push, mm/s")
    saved = load_directions()
    parser.add_argument("--invert-x", action=argparse.BooleanOptionalAction, default=saved.get("invert_x", False),
                        help="reverse left/right for sticks and D-pad (default: saved setting)")
    parser.add_argument("--invert-y", action=argparse.BooleanOptionalAction, default=saved.get("invert_y", False),
                        help="reverse forward/back for sticks and D-pad (default: saved setting)")
    parser.add_argument("--accel", type=float, default=400.0,
                        help="session acceleration in mm/s^2 (firmware value restored on exit; 0 = leave firmware's)")
    parser.add_argument("--yaw", type=float, default=0,
                        help="extra rotation of operator XY into arm XY, in degrees (applied after --mount)")
    parser.add_argument("--mount", choices=MOUNTS, default=saved.get("mount", "behind"),
                        help="where the arm sits relative to the operator: behind (operator behind the base), "
                             "facing (arm faces the operator), left or right (base on operator's left/right). "
                             "Default: saved setting, else behind")
    args = parser.parse_args()
    if args.list:
        from pygame._sdl2 import controller
        from serial.tools import list_ports
        controller.init()
        try:
            for i in range(controller.get_count()):
                print(f"Controller {i}: {controller.name_forindex(i)}")
            for port in list_ports.comports():
                print(f"Serial {port.device}: {port.description}")
        finally:
            controller.quit()
        return
    cfg = Settings(args.step_xy, args.step_z, args.speed_xy, args.speed_z, args.yaw, args.mount,
                   args.invert_x, args.invert_y)
    save_directions(cfg)  # Explicit flags become the remembered setting.
    print(f"Directions: mount={cfg.mount} invert_x={cfg.invert_x} invert_y={cfg.invert_y} "
          f"(saved in {DIRECTIONS_FILE.name})")
    if not args.port:
        print("Simulated arm. Press an action button to print its XYZ.")
        run_pad(SimArm(), settings=cfg, controller_index=args.controller, on_settings=save_directions)
        return
    if not (math.isfinite(args.accel) and 0 <= args.accel <= 1000):
        parser.error("--accel must be between 0 and 1000 mm/s^2")
    run_dexarm(args.port, settings=cfg, controller_index=args.controller, on_settings=save_directions,
               accel=args.accel or None)


if __name__ == "__main__":
    main()
