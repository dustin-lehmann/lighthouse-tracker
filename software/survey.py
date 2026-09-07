#!/usr/bin/env python3
"""
survey.py — one-shot static survey of the Lighthouse base stations.

Mount the reference tracker at its known testbed pose, keep EVERYTHING still,
then run this. It averages many samples, computes the base-station poses in the
testbed frame, prints them, and writes survey_result.json.

    python survey.py --config config.json                       # backend from config
    python survey.py --config config.json --backend libsurvive
    python survey.py --config config.json --out survey_result.json

If tracker_mount_in_testbed is left at identity (or the tracker isn't found),
results come out in the raw source frame instead (frame="steamvr").
"""
import argparse
import json

import core as sl
import sources


def _fmt(pose):
    if pose is None:
        return "    (not available)"
    q = pose["quat_wxyz"]
    p = pose["pos_xyz"]
    return ("    pos  [m]   {:+.4f} {:+.4f} {:+.4f}\n"
            "    quat wxyz  {:+.4f} {:+.4f} {:+.4f} {:+.4f}").format(*p, *q)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--backend", default=None, choices=["openvr", "libsurvive"])
    ap.add_argument("--out", default="survey_result.json")
    args = ap.parse_args()

    cfg = sl.load_config(args.config)
    src = sources.make_source(args.backend, cfg)

    n = cfg["survey"]["num_samples"]
    rate = cfg["survey"]["sample_rate_hz"]
    print(f"Averaging {n} samples @ {rate:g} Hz — hold everything still...")
    T_W_A = src.sample_T("A", n, rate)
    T_W_B = src.sample_T("B", n, rate)
    T_W_trk = src.sample_T("tracker", n, rate)

    if T_W_A is None:
        print("[error] base A produced no valid samples — is it visible / powered?")
        return

    T_tb_A, T_tb_B, T_A_B, T_tb_trk, frame = sl.compute_survey(T_W_A, T_W_B, T_W_trk, cfg)
    payload = sl.build_payload(T_tb_A, T_tb_B, T_A_B, T_tb_trk, frame,
                               src.label("A"), src.label("B"))

    print(f"\n=== survey result (frame: {frame}) ===")
    if frame == "steamvr":
        print("  [note] no testbed mount pose applied — these are in the raw source")
        print("         frame. Set tracker_mount_in_testbed in the config for testbed coords.\n")
    print(f"base A ({payload['base_A']['serial']})  -> SetWorldA / in_world:")
    print(_fmt(payload["base_A"]["in_world"]))
    print(f"\nbase B ({payload['base_B']['serial']})  in_world:")
    print(_fmt(payload["base_B"]["in_world"]))
    print("\nbase B relative to base A  -> SetBaseB / base_B.in_A:")
    print(_fmt(payload["base_B"]["in_A"]))
    print("\ntracker in_world (sanity check — should match the mount pose):")
    print(_fmt(payload["tracker"]["in_world"]))

    with open(args.out, "w") as f:
        json.dump(payload, f, indent=2)
    print(f"\nWrote {args.out}")


if __name__ == "__main__":
    main()
