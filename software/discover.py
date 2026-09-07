#!/usr/bin/env python3
"""
discover.py — list the tracked devices the chosen backend sees.

Run this FIRST. It prints the base stations and tracker so you can fill in the
config:
  * openvr     -> base_A_serial / base_B_serial / tracker_serial  (LHB-/LHR-)
  * libsurvive -> base_A_name / base_B_name / tracker_name         (e.g. LH0, T20)

    python discover.py --backend openvr
    python discover.py --backend libsurvive
    python discover.py --backend libsurvive --watch   # stream the tracker pose
"""
import argparse
import time

import core as sl
import sources


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--backend", default=None, choices=["openvr", "libsurvive"])
    ap.add_argument("--watch", action="store_true",
                    help="after listing, stream the resolved tracker's pose")
    ap.add_argument("--rate", type=float, default=30.0)
    args = ap.parse_args()

    cfg = sl.load_config(args.config)
    src = sources.make_source(args.backend, cfg)

    print("\n=== discovered devices ===")
    for name, info in src.list_objects():
        print(f"  {name:24s} {info}")

    resolved = {r: src.label(r) for r in ("A", "B", "tracker")}
    print(f"\nresolved roles: A={resolved['A']}  B={resolved['B']}  "
          f"tracker={resolved['tracker']}")
    print("Put these into config.json so they don't depend on discovery order.")

    if not args.watch:
        return

    print("\n=== watching tracker (Ctrl-C to stop) ===")
    print("  x      y      z       qw     qx     qy     qz")
    interval = 1.0 / args.rate
    try:
        while True:
            t0 = time.time()
            T = src.get_T("tracker", src.snapshot())
            if T is not None:
                q, p = sl.T_to_quat_pos(T)
                print("\r" + "  ".join(f"{x:+.3f}" for x in (*p, *q)), end="")
            dt = interval - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
