#!/usr/bin/env python3
"""
solve_from_angles.py — off-board pose solver / debugger.

The point of this tool: take the tracker's RAW per-sensor bearings and solve the
position on the PC, using libsurvive's surveyed base poses, IN ONE FRAME. That
removes the −Z/+Z convention bridging that bites the on-chip solver, gives full
observability (we can search conventions and watch the residual), and lets us see
whether the positioning is fundamentally sound — with no firmware reflash to iterate.

It listens for two UDP streams:
  * the base-station survey   (:8051, schema "vive-lighthouse-survey/1")
        -> base A / base B poses in the TESTBED frame (base_*.in_world)
  * the tracker's raw bearings(:8052, schema "vive-tracker-angles/1")
        -> per-sensor sweep angles, forwarded by the ESP32

For each bearings packet it reconstructs, per base, the ray for each photodiode and
TRIANGULATES it. It SEARCHES the angle->direction convention (sign of each axis,
and an axis swap) and keeps the one whose two rays actually meet (smallest gap) and
land in front of both bases. The winning convention + the triangulated point (in
testbed coordinates) are printed, so we can read off both "does it work" and "which
convention is correct".

    python solve_from_angles.py        # just run it (config is the constants below)

No command-line args — edit the CONFIG constants below, then Run it straight from
PyCharm. Run it on the PC that publishes the survey, with the calibration app
Publishing (so base poses arrive on :8051) and the ESP32 on WiFi (so angles
arrive on :8052).
"""
import json
import select
import socket
import time

import numpy as np
import core as sl

# --- config (edit here; no command-line args, so it runs straight from PyCharm) ---
SURVEY_PORT = 8051     # base-station survey (calibration app Publish)
ANGLES_PORT = 8052     # raw bearings forwarded by the ESP32
SENSOR      = 4        # primary sensor (center diode); resolves the convention
SHOW_ALL    = True     # also triangulate every other sensor with the resolved convention
PRINT_RATE_HZ = 4.0    # console print rate

# Photodiode positions in the tracker BODY frame (mm -> m), for reference only.
SENSOR_BODY = [(0.026, 0, 0), (0, 0.026, 0), (0, -0.026, 0), (-0.026, 0, 0), (0, 0, 0)]

# Angle->direction conventions to search: (sx, sy, sz, swap). swap exchanges the
# two rotor axes. Same convention is applied to BOTH bases in a hypothesis.
CONVS = [(sx, sy, sz, sw)
         for sx in (1, -1) for sy in (1, -1) for sz in (1, -1) for sw in (False, True)]


def pose_to_Rt(d):
    """{quat_wxyz,pos_xyz} -> (R 3x3, t 3) in whatever frame the pose is given."""
    R = sl.quat_to_mat(np.asarray(d["quat_wxyz"], float))
    t = np.asarray(d["pos_xyz"], float)
    return R, t


def ray_dir(R_world_base, a0, a1, conv):
    """World-frame unit ray direction for sweep angles (a0,a1) under a convention."""
    sx, sy, sz, sw = conv
    if sw:
        a0, a1 = a1, a0
    d = np.array([sx * np.tan(a0), sy * np.tan(a1), float(sz)])
    d /= np.linalg.norm(d)
    return R_world_base @ d


def closest_point(o1, d1, o2, d2):
    """Closest approach of rays o+s*d (d unit). Returns (midpoint, s1, s2, gap)."""
    b = float(d1 @ d2)
    w0 = o1 - o2
    dd = float(d1 @ w0)
    ee = float(d2 @ w0)
    denom = 1.0 - b * b
    if abs(denom) < 1e-9:                       # near-parallel
        return None, 0.0, 0.0, 1e9
    s1 = (b * ee - dd) / denom
    s2 = (ee - b * dd) / denom
    P = o1 + s1 * d1
    Q = o2 + s2 * d2
    return 0.5 * (P + Q), s1, s2, float(np.linalg.norm(P - Q))


def triangulate(oA, RA, oB, RB, a, b, convs=CONVS):
    """Best (pos, gap, conv) over the convention search; None if no valid hypothesis."""
    best = (None, 1e9, None)
    for c in convs:
        dA = ray_dir(RA, a[0], a[1], c)
        dB = ray_dir(RB, b[0], b[1], c)
        p, s1, s2, gap = closest_point(oA, dA, oB, dB)
        if p is None or s1 <= 0 or s2 <= 0:     # must be in front of both bases
            continue
        if gap < best[1]:
            best = (p, gap, c)
    return best


def main():
    s_sv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s_sv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s_sv.bind(("", SURVEY_PORT))
    s_an = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s_an.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s_an.bind(("", ANGLES_PORT))
    print(f"listening: survey udp/{SURVEY_PORT}, angles udp/{ANGLES_PORT}")
    print("waiting for the survey (base poses) and the ESP32 angle stream…")

    bases = {}            # 'A'/'B' -> (R, t) in testbed frame
    last_print = 0.0
    interval = 1.0 / max(0.5, PRINT_RATE_HZ)

    while True:
        r, _, _ = select.select([s_sv, s_an], [], [])
        for s in r:
            try:
                data, _ = s.recvfrom(8192)
                msg = json.loads(data.decode())
            except (ValueError, OSError):
                continue

            if msg.get("schema") == "vive-lighthouse-survey/1":
                A = msg.get("base_A", {}).get("in_world")
                B = msg.get("base_B", {}).get("in_world")
                if A:
                    bases["A"] = pose_to_Rt(A)
                if B:
                    bases["B"] = pose_to_Rt(B)
                continue

            if msg.get("schema") != "vive-tracker-angles/1":
                continue
            if "A" not in bases or "B" not in bases:
                continue
            if time.time() - last_print < interval:
                continue
            last_print = time.time()

            RA, oA = bases["A"]
            RB, oB = bases["B"]
            haveA, haveB = msg["haveA"], msg["haveB"]

            def bearings(i):
                return (msg["aA0"][i], msg["aA1"][i]), (msg["aB0"][i], msg["aB1"][i])

            both = [i for i in range(5) if (haveA >> i) & 1 and (haveB >> i) & 1]
            if not both:
                seenA = [i for i in range(5) if (haveA >> i) & 1]
                seenB = [i for i in range(5) if (haveB >> i) & 1]
                print(f"no sensor seen by both bases  (A sees {seenA}, B sees {seenB})")
                continue
            si = SENSOR if SENSOR in both else both[0]   # fall back if the center diode is hidden

            a, b = bearings(si)
            p, gap, conv = triangulate(oA, RA, oB, RB, a, b)
            if p is None:
                print(f"S{si}: no valid intersection in any convention")
                continue
            out = (f"S{si}: ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m  "
                   f"gap={gap*1000:5.0f} mm  conv={conv}")
            if SHOW_ALL:
                extra = []
                for i in range(5):
                    if i == si or not ((haveA >> i) & 1 and (haveB >> i) & 1):
                        continue
                    ai, bi = bearings(i)
                    pi, gi, _ = triangulate(oA, RA, oB, RB, ai, bi, [conv])  # use the resolved conv
                    if pi is not None:
                        extra.append(f"S{i}({pi[0]:+.2f},{pi[1]:+.2f},{pi[2]:+.2f})")
                if extra:
                    out += "  | " + " ".join(extra)
            print(out)



if __name__ == "__main__":
    main()
