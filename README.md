# DexArm Xbox Jog

Jog a **Rotrics DexArm** with an **Xbox 360 gamepad**, and capture the arm's XYZ position with a button press. It was built for positioning a probe under a microscope: the sticks do fast, proportional travel and the D-pad and bumpers do 0.05 mm fine steps.

It's one Python file (`dexarm_pad.py`) that you can run as a program or import as a library, plus a test suite that runs without hardware.

---

## Contents

- [Hardware and connections](#hardware-and-connections)
- [Install](#install)
- [Quick start](#quick-start)
- [Controls](#controls)
- [Stick speed levels and acceleration](#stick-speed-levels-and-acceleration)
- [Directions: where you stand (`--mount`)](#directions-where-you-stand---mount)
- [Command-line options](#command-line-options)
- [Using it from your own code](#using-it-from-your-own-code)
- [Scanning between two points](#scanning-between-two-points-dexarm_scanpy)
- [How motion works](#how-motion-works)
- [Firmware notes](#firmware-notes)
- [Safety](#safety)
- [Troubleshooting](#troubleshooting)
- [Tests](#tests)
- [References](#references)
- [License](#license)

---

## Hardware and connections

Both devices plug into USB ports on the same PC, but they're opened in different ways:

| Device | How the PC sees it | How the driver selects it |
|---|---|---|
| Rotrics DexArm | USB serial port (e.g. `COM4`, `/dev/ttyACM0`), 115200 baud | `--port COM4` |
| Xbox 360 gamepad | Game controller (XInput / SDL), **not** a COM port | `--controller 0` (index, default 0) |

`--list` shows both:

```
Controller 0: Controller (Afterglow Gamepad for Xbox 360)
Serial COM4: USB Serial Device (COM4)
```

Notes:
- **Gamepad:** any controller SDL recognises as an Xbox 360 pad works. Wired and third-party pads such as Afterglow have been tested. A wireless pad needs its wireless receiver, because a Play & Charge cable does not carry input.
- **Arm power:** the arm's **own power supply must be plugged in and switched on**. Over USB alone, the arm answers commands but the motors don't move.
- **Serial port:** only one program can hold it, so close Rotrics Studio first.

Tested with DexArm hardware V3.2, firmware V2.1.11, pen module, on Windows 11 with Python 3.12.

## Install

Use Python 3.11 or 3.12.

**Windows (PowerShell):**

```powershell
git clone https://github.com/juan103/dexarm-xbox-jog.git
cd dexarm-xbox-jog
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
```

**Linux / macOS:**

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

On Linux your user needs access to the serial device (usually the `dialout` group) and to the gamepad.

Dependencies are `pygame` 2.6.1 (SDL2 game controllers and the jog window) and `pyserial` 3.5.

## Quick start

1. **Find your devices:**
   ```powershell
   .\.venv\Scripts\python.exe dexarm_pad.py --list
   ```
2. **Try the gamepad with a simulated arm.** Nothing moves; press A to print the simulated XYZ.
   ```powershell
   .\.venv\Scripts\python.exe dexarm_pad.py
   ```
3. **Run the real arm.** Use your port and [where you stand](#directions-where-you-stand---mount):
   ```powershell
   .\.venv\Scripts\python.exe dexarm_pad.py --port COM4 --mount facing
   ```
4. Clear the homing path, click the jog window, and press **H** to home the arm.
5. Let go of all controls. The window then shows **Jog enabled**.
6. Jog with the sticks and D-pad. Press **A/B/X/Y/LT/RT** to report a position. Press **Esc** to quit.

Your mount and direction flips are saved to `dexarm_directions.json`. From the second run on, `dexarm_pad.py --port COM4` is enough.

## Controls

| Input | Action |
|---|---|
| **Left stick** | Move in XY (horizontal plane). Speed is proportional to how far you push. |
| **Right stick** | Up/down moves Z. Left/right moves X (whichever stick is pushed further sideways wins). |
| **D-pad** | One fine XY step per press (default 0.05 mm). |
| **LB / RB** | One fine Z step per press: LB down, RB up. |
| **Start / Back (Select)** | Stick speed level up / down. See [speed levels](#stick-speed-levels-and-acceleration). |
| **A, B, X, Y, LT, RT** | Read the arm position and pass `(position, button)` to your handler. The default handler prints it. |
| Keyboard **H** | Home the arm. This is required once at the start. |
| Keyboard **X** / **Y** | Flip left/right or forward/back live. The change is saved. |
| Keyboard **Esc** | Quit, or close the window. |

Directions are from **your** point of view: stick right means "to my right", and stick up means "away from me" in XY or "lift" in Z.

Behaviour details:
- **Dead zone:** the sticks have a 15% dead zone and a linear response above it.
- **Paused states:** jogging pauses while the window is out of focus, and until all controls are released after start, homing or a direction flip.
- **Triggers:** LT and RT fire once when pressed past 60% and re-arm below 30%. A held button fires once.
- **Disconnect:** unplugging the gamepad ends the session.

## Stick speed levels and acceleration

The **Start** and **Back** buttons cycle through four stick speed levels. The level is shown in the window, and the D-pad and bumper steps are not affected.

| Level | Multiplier | XY at full push | Z at full push |
|---|---|---|---|
| SLOW | ⅓× | 5 mm/s | 2.7 mm/s |
| NORMAL (start) | 1× | 15 mm/s | 8 mm/s |
| FAST | 2× | 30 mm/s | 16 mm/s |
| MAX | 3× | 45 mm/s | 24 mm/s |

The base speeds come from `--speed-xy` and `--speed-z`.

**Acceleration.** The DexArm's stock travel acceleration is 60 mm/s², which makes the arm take about 0.6 s to stop from 25 mm/s. After homing, the driver raises it to **400 mm/s²** for the session:

- It sets `M204` in RAM and never runs `M500`, so nothing is saved on the arm.
- The firmware's own value is restored when the window closes, and a power cycle also resets it.
- `--accel 0` leaves the firmware setting alone. Accepted values are 0 to 1000.

Measured on the arm: an up/down Z stream at 25 mm/s, repeated at each acceleration, returned to identical encoder counts every time, so no steps were lost.

| Acceleration (mm/s²) | Stop time after stick release |
|---|---|
| 60 (stock) | 563 ms |
| 150 | 282 ms |
| 250 | ~190 ms |
| **400 (default)** | **141 ms** |
| 600 | 94 ms |

## Directions: where you stand (`--mount`)

The DexArm's frame has its origin at the base. **+Y** is the direction the arm reaches, **+X** is to the right when you stand behind the base, and **+Z** is up.

`--mount` picks a 3×3 matrix that turns your stick directions into arm directions:

| `--mount` | Where you stand | Stick right → | Stick up → | Matrix (rows = arm X, Y, Z) |
|---|---|---|---|---|
| `behind` (default) | Behind the base, looking where it reaches | +X | +Y | `[[1,0,0],[0,1,0],[0,0,1]]` |
| `facing` | In front, with the arm reaching toward you (verified on hardware) | −X | −Y | `[[-1,0,0],[0,-1,0],[0,0,1]]` |
| `left` | Base on your left, reaching to your right | +Y | −X | `[[0,-1,0],[1,0,0],[0,0,1]]` |
| `right` | Base on your right, reaching to your left | −Y | +X | `[[0,1,0],[-1,0,0],[0,0,1]]` |

Z is never remapped. The final matrix is `M = R_z(yaw) · M_mount · F`:
- `R_z(yaw)` comes from `--yaw`, for a small angle correction or a rotated microscope image.
- `F` is the X/Y flips from `--invert-x`, `--invert-y`, or the X/Y keys.

The window shows the active mount, flips and speed level.

> If both axes feel reversed, you are probably using the wrong mount, for example `behind` while standing in front. Check the first line of the jog window.

## Command-line options

| Option | Default | Meaning |
|---|---|---|
| `--list` | | List gamepads and serial ports, then exit |
| `--port PORT` | (none = simulated arm) | DexArm serial port, e.g. `COM4`, `/dev/ttyACM0` |
| `--controller N` | `0` | Gamepad index from `--list` |
| `--mount {behind,facing,left,right}` | saved, else `behind` | Where you stand relative to the arm |
| `--invert-x` / `--no-invert-x` | saved, else off | Flip left/right |
| `--invert-y` / `--no-invert-y` | saved, else off | Flip forward/back |
| `--yaw DEG` | `0` | Extra rotation of XY controls, applied after the mount |
| `--speed-xy MM_S` | `15` | XY stick speed at full push (NORMAL level) |
| `--speed-z MM_S` | `8` | Z stick speed at full push (NORMAL level) |
| `--step-xy MM` | `0.05` | D-pad step |
| `--step-z MM` | `0.05` | LB/RB step |
| `--accel MM_S2` | `400` | Session acceleration; `0` keeps the firmware value |

Options given on the command line replace the saved direction settings.

## Using it from your own code

```python
from dexarm_pad import Position, Settings, run_dexarm

def on_action(position: Position, button: str) -> None:
    # position: immutable (x, y, z) in millimetres; button: "A", "B", "X", "Y", "LT" or "RT"
    print(position.x, position.y, position.z, button)

if __name__ == "__main__":
    run_dexarm("COM4", on_action, settings=Settings(mount="facing"))
```

- **Threading:** `run_dexarm` (and `run_pad`) own the SDL event loop and must run on the **main thread**. The callback runs synchronously in event order. Push work onto a queue if it is slow.
- **Fresh positions only:** the callback receives a fresh position read after any queued motion has finished. If the read fails, the driver raises an error instead of handing you a stale value.
- **One serial owner:** keep a single owner of the arm's serial connection.
- **Without hardware:** `run_pad(SimArm(), on_action)` uses the real gamepad with a simulated arm.
- **Lower level:** the `DexArm` class provides `home()`, `position()`, `jog(delta, feed, wait=True)`, `settle()`, `acceleration()` and `set_acceleration()`. `operator_matrix()` and `transform()` expose the direction math.

## Scanning between two points (`dexarm_scan.py`)

Teach a START and an END with the gamepad, then let the arm visit equally spaced points on the line between them. At each point it stops at the taught height and at a number of height steps above it. At every stop it runs your script and **waits for it to finish** before moving on.

It was written for a fibre probe on the arm with an FTIR controlled by a separate Python script, but the hook can be anything.

**1. Teach** — jog as usual; **A** saves START, **B** saves END, **Esc** ends. The points go to `scan_points.json`.

```powershell
.\.venv\Scripts\python.exe dexarm_scan.py teach --port COM4
```

**2. Check the path** — prints every move; nothing moves.

```powershell
.\.venv\Scripts\python.exe dexarm_scan.py plan --points 5 --z-steps 3 --z-step 1
```

**3. Run** — without `--port` it runs on the simulated arm, which is a full dry run of your hook.

```powershell
.\.venv\Scripts\python.exe dexarm_scan.py run --points 5 --z-steps 3 --z-step 1 --hook example_hook.py
.\.venv\Scripts\python.exe dexarm_scan.py run --port COM4 --points 5 --z-steps 3 --z-step 1 --hook my_ftir.py
```

On the real arm it prints the plan and waits for Enter. Run it in the same power-on session as `teach`, or add `--home` after a power cycle.

**The path.** At each point: taught height (z0), then `--z-steps` steps of `--z-step` mm up. Sideways moves only happen at a clearance height: the highest stop of **both** the point being left and the point being approached, plus `--travel-lift`. That includes the first approach: wherever the arm is when you start, it lifts straight up, travels level, then descends. `plan` prints all of it.

| Option | Default | Meaning |
|---|---|---|
| `--points N` | 5 | Stops along the line |
| `--z-steps N` | 3 | Height steps at each point |
| `--z-step MM` | 1 | Size of each height step; negative steps down |
| `--no-ends` | | Only points strictly between START and END |
| `--no-base` | | Skip the stop at the taught height |
| `--travel-lift MM` | 0 | Extra clearance while travelling |
| `--dwell S` | 0 | Wait at each stop before the hook, e.g. to let the fibre stop swinging |
| `--speed-xy`, `--speed-z` | 10, 5 mm/s | Travel and height-move speeds |
| `--start X Y Z`, `--end X Y Z` | saved | Override the taught points |
| `--hook` | none | `script.py` or `module:function` |
| `--hook-timeout S` | none | Abort if a hook script runs longer |
| `--log FILE` | none | One JSON line per completed stop |

**The hook.** A script is run as `python script.py <step-json>`; the same JSON is in the `DEXARM_STEP` environment variable. See [`example_hook.py`](example_hook.py).

```json
{"number": 5, "total": 20, "point_index": 1, "points": 5, "z_index": 0, "z_levels": 4,
 "target": [10.0, 300.0, 0.0], "position": [10.0, 300.0, 0.0], "base": [10.0, 300.0, 0.0]}
```

- Exit code 0 continues. Any other exit code, an exception, a timeout or Ctrl+C **stops the scan and lifts the arm** straight up to the scan's highest height.
- To stay in one Python process, pass `--hook mymodule:myfunction`; the function receives a `Step` object. Or call `run_scan(arm, start, end, ScanConfig(...), hook)` from your own code.
- `position` is what the arm reports. On firmware without `M895` that is the commanded position.
- The script runs unbuffered, in the directory you started the scan from, so relative paths in your script resolve there.
- `--hook-timeout` stops the script itself; programs it launched may keep running.
- With `--log`, each stop is written as it completes, and a failed stop is recorded too, so an aborted scan keeps its log.
- After Ctrl+C the driver first waits for the move in progress to finish (the firmware cannot cancel a queued move), then lifts. If it prints `LIFT NOT CONFIRMED`, check the arm before doing anything else.

There is no gamepad control during a run; the terminal's Ctrl+C is the software stop and the power switch is the emergency stop.

## How motion works

- **Fine steps** (D-pad, LB/RB) send one absolute `G1` and wait for `M400`, so each press completes before the next.
- **Stick motion** is streamed as 30 ms segments, with about two segments queued ahead. The firmware blends them into one continuous move. When you release the stick, or before a button reports a position, the driver waits for `M400`.
  - The first version sent one move at a time and waited for each to finish. The arm then accelerated from zero every few hundredths of a millimetre and barely moved.
- **Position tracking:** each jog reads `M114` and checks it against the driver's last target within 0.011 mm. It refuses to continue if the controller's position has diverged, for example after an unreachable move.
- **Errors:** a firmware `error` or `Unknown command` reply raises an exception. The driver still consumes the trailing `ok`, so the next command doesn't read a stale reply.

## Firmware notes

- **Position readout:** button presses try `M895`, which gives encoder-derived XYZ. Firmware V2.1.11 doesn't support it ("Unknown command"). The driver then prints a one-time notice and uses `M114`, which is the **commanded** position, not a measurement. Update the firmware if you need measured positions.
- **Homing:** uses `M1112`, then `M400` and `G90`.
- **Tool offset:** positions use the arm's configured front-module offset. Calibrate the real offset of your probe or needle tip if you need absolute tip coordinates.

## Safety

- **Emergency stop:** there is no software keep-out zone and no contact sensing. The arm's **power switch** is the emergency stop.
- **New setups:** verify directions with small moves in free space before working near a microscope or device.
- **Stopping distance:** at MAX speed the arm still travels a few millimetres after release. Use SLOW or NORMAL, or the D-pad, near anything fragile.
- **Queued presses:** D-pad and bumper presses queue up. Tapping fast with large `--step-*` values keeps the arm moving until the queue empties.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Arm doesn't move; homing "finishes" in ~2 s | The arm's power supply is off. USB alone powers the logic but not the motors. |
| `could not open port 'COM4': Access is denied` | Another program holds the port: Rotrics Studio, or another `dexarm_pad.py` window. |
| `No mapped gamepad at that index` | Check `--list` and pass `--controller N`. |
| Window says "Paused" | Click the window, then release every stick, button and trigger. |
| Both axes reversed | Wrong `--mount` for where you stand. |
| One axis reversed | Press X or Y in the window. The flip is saved. |
| Sticks feel slow | Press Start to raise the speed level, or raise `--speed-xy` and `--speed-z`. |
| Arm takes a while to stop | Raise `--accel`. Values up to 600 tested clean. |

## Tests

```powershell
.\.venv\Scripts\python.exe -m unittest -v
```

The tests use a scripted fake serial port and cover these areas, with no hardware needed:
- the command protocol, including error handling and the `M895` → `M114` fallback;
- streamed jogs;
- the mount matrices and flips;
- the stick response;
- speed levels;
- acceleration read, set and restore.

## References

- [Rotrics G-code and SDK reference](https://manual.rotrics.com/gcode/api-and-sdk)
- [Rotrics DexArm firmware (Marlin fork), `M_dexarm.cpp`](https://github.com/Rotrics-Dev/Marlin_For_DexArm/blob/DexArm_Dev/Marlin/src/gcode/control/M_dexarm.cpp)
- [Rotrics DexArm API and serial settings](https://github.com/Rotrics-Dev/DexArm_API)
- [pygame SDL2 game controller API](https://www.pygame.org/docs/ref/sdl2_controller.html)

## License

[MIT](LICENSE)
