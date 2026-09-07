#!/usr/bin/env python3
"""
visualize.py — live top-down (x/z) plot of the base stations and the tracker.

A quick sanity check that the backend is tracking and the geometry looks right.
Base stations are blue squares, the tracker a red dot + heading arrow. Plots in
the testbed frame if a mount pose is configured, else the raw source frame.
Requires matplotlib.

    python visualize.py --config config.json
    python visualize.py --config config.json --backend libsurvive
"""
import argparse
import math

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim

import core as sl
import sources

# Which LOCAL axis of the tracker the heading arrow points along. If it points
# the wrong way try (0,0,-1), (0,0,1), (-1,0,0), (0,1,0), (0,-1,0).
FORWARD_LOCAL = np.array([1.0, 0.0, 0.0])
ARROW_LEN = 0.5  # meters


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--backend", default=None, choices=["openvr", "libsurvive"])
    args = ap.parse_args()
    cfg = sl.load_config(args.config)
    src = sources.make_source(args.backend, cfg)

    fig, ax = plt.subplots()
    ax.set_aspect("equal")
    ax.grid(True)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("z [m]")

    # static base stations (drawn once)
    snap = src.snapshot()
    T_trk0 = src.get_T("tracker", snap)
    pts = []
    for label in ("A", "B"):
        T_W = src.get_T(label, snap)
        if T_W is None:
            continue
        T_tb, _, _, _, frame = sl.compute_survey(T_W, None, T_trk0, cfg)
        x, z = T_tb[0, 3], T_tb[2, 3]
        ax.plot(x, z, "bs", markersize=14)
        ax.annotate(f"base {label}", (x, z))
        pts.append((x, z))
        ax.set_title(f"frame: {frame}")

    if pts:
        xs, zs = zip(*pts)
        pad = 1.5
        ax.set_xlim(min(xs) - pad, max(xs) + pad)
        ax.set_ylim(min(zs) - pad, max(zs) + pad)
    else:
        ax.set_xlim(-5, 5)
        ax.set_ylim(-5, 5)

    dot, = ax.plot([], [], "ro", markersize=10)
    arrow = ax.quiver([0], [0], [0], [0], angles="xy", scale_units="xy",
                      scale=1, color="r", width=0.008)
    text = ax.text(0, 0, "", fontsize=9, color="r")

    def update(_):
        s = src.snapshot()
        T_W = src.get_T("tracker", s)
        if T_W is None:
            return dot, arrow, text
        _, _, _, T_tb, _ = sl.compute_survey(src.get_T("A", s), None, T_W, cfg)
        x, z = T_tb[0, 3], T_tb[2, 3]
        fwd = T_tb[:3, :3] @ FORWARD_LOCAL
        fx, fz = fwd[0], fwd[2]
        norm = math.hypot(fx, fz)
        if norm > 1e-3:
            fx, fz = fx / norm, fz / norm
        dot.set_data([x], [z])
        arrow.set_offsets([[x, z]])
        arrow.set_UVC([fx * ARROW_LEN], [fz * ARROW_LEN])
        text.set_position((x + 0.05, z + 0.05))
        text.set_text(f"({x:.2f}, {z:.2f})  {math.degrees(math.atan2(fz, fx)):+.1f}°")
        return dot, arrow, text

    ax.invert_yaxis()
    _ani = anim.FuncAnimation(fig, update, interval=50, blit=False)
    plt.show()


if __name__ == "__main__":
    main()
