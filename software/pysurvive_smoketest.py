#!/usr/bin/env python3
"""Smoke test for the pysurvive Python bindings.

Opens a libsurvive SimpleContext and prints a handful of live pose updates,
then exits. Confirms that the Python path receives real tracking data
(not just that `import pysurvive` works).

Run on the tracking host inside the vive venv:
    ~/.virtualenvs/vive/bin/python pysurvive_smoketest.py
"""

import sys
import time

import pysurvive

MAX_UPDATES = 20       # stop after this many pose updates
TIMEOUT_S = 20.0       # ...or after this many seconds, whichever comes first


def main() -> int:
    ctx = pysurvive.SimpleContext(sys.argv)
    if ctx is None:
        print("ERROR: could not create libsurvive context", file=sys.stderr)
        return 1

    print(f"Context up. Collecting up to {MAX_UPDATES} pose updates "
          f"(max {TIMEOUT_S:.0f}s)...")

    start = time.monotonic()
    count = 0

    while ctx.Running() and count < MAX_UPDATES:
        if time.monotonic() - start > TIMEOUT_S:
            print("Timed out waiting for pose updates.")
            break

        obj = ctx.NextUpdated()
        if obj is None:
            continue

        pose = obj.Pose()[0]          # (SurvivePose, timecode)
        pos = pose.Pos                # (x, y, z) in metres
        rot = pose.Rot                # quaternion (w, x, y, z)
        name = obj.Name().decode() if isinstance(obj.Name(), bytes) else obj.Name()

        print(f"[{count:02d}] {name:>8}  "
              f"pos=({pos[0]:+.3f}, {pos[1]:+.3f}, {pos[2]:+.3f}) m  "
              f"quat=({rot[0]:+.3f}, {rot[1]:+.3f}, {rot[2]:+.3f}, {rot[3]:+.3f})")
        count += 1

    if count == 0:
        print("No pose updates received. Check that base stations are on and "
              "the tracker has line-of-sight.", file=sys.stderr)
        return 2

    print(f"OK: received {count} pose update(s). Python bindings stream live data.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
