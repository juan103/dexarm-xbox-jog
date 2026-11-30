"""Example hook for dexarm_scan.py: runs once at every stop of the scan.

The arm waits until this script exits. Exit code 0 continues the scan; any
other exit code (or an uncaught exception) stops it and lifts the arm.

    python dexarm_scan.py run --hook example_hook.py
"""
import json
import sys
import time

step = json.loads(sys.argv[1])  # Also available in the DEXARM_STEP environment variable.

x, y, z = step["position"]
print(f"  hook: stop {step['number']}/{step['total']}  point {step['point_index'] + 1}/{step['points']}  "
      f"height {step['z_index']}  at X {x:.3f} Y {y:.3f} Z {z:.3f}")

# Replace this with your measurement / orchestration.
time.sleep(0.2)
