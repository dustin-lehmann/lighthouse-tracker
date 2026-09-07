#!/usr/bin/env python3
"""
stream.py — continuously publish the Lighthouse survey over the network (UDP).

The PC reads the tracking backend live, computes the base-station poses in the
testbed frame each tick, and sends them as a JSON datagram. The Raspberry Pi
listens and (later) relays them to the tracker PCBs over UART. See
pi_receiver_example.py.

    python stream.py --config config.json
    python stream.py --config config.json --backend libsurvive --print
    python stream.py --host 10.0.1.48 --port 8051 --rate 30

The base stations are static, so a low rate (a few Hz) is plenty; the default
just keeps a fresh value flowing so a Pi can start late and still get it.
"""
import argparse
import json
import socket
import time

import core as sl
import sources


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--backend", default=None, choices=["openvr", "libsurvive"])
    ap.add_argument("--host", default=None, help="override network.host")
    ap.add_argument("--port", type=int, default=None, help="override network.port")
    ap.add_argument("--rate", type=float, default=None, help="override network.rate_hz")
    ap.add_argument("--print", dest="echo", action="store_true",
                    help="also print each sent message")
    args = ap.parse_args()

    cfg = sl.load_config(args.config)
    net = cfg["network"]
    host = args.host or net["host"]
    port = args.port or net["port"]
    rate = args.rate or net["rate_hz"]

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if net.get("broadcast"):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    src = sources.make_source(args.backend, cfg)
    serial_A, serial_B = src.label("A"), src.label("B")

    if sl.mount_is_identity(cfg):
        print("[note] tracker_mount_in_testbed is identity -> streaming in raw source "
              "frame. Set it in the config for testbed coordinates.")
    print(f"Streaming survey to {host}:{port} @ {rate:g} Hz (Ctrl-C to stop)")

    interval = 1.0 / rate
    sent = 0
    try:
        while True:
            t0 = time.time()
            snap = src.snapshot()
            T_W_A = src.get_T("A", snap)
            T_W_B = src.get_T("B", snap)
            T_W_trk = src.get_T("tracker", snap)

            if T_W_A is not None:
                T_tb_A, T_tb_B, T_A_B, T_tb_trk, frame = sl.compute_survey(
                    T_W_A, T_W_B, T_W_trk, cfg)
                payload = sl.build_payload(T_tb_A, T_tb_B, T_A_B, T_tb_trk,
                                           frame, serial_A, serial_B)
                sock.sendto(json.dumps(payload).encode(), (host, port))
                sent += 1
                if args.echo:
                    p = payload["base_A"]["in_world"]["pos_xyz"]
                    print(f"\r[{sent}] frame={payload['frame']} bases={payload['n_bases']} "
                          f"A.pos=({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f})   ", end="")

            dt = interval - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
    except KeyboardInterrupt:
        print(f"\nStopped after {sent} messages.")


if __name__ == "__main__":
    main()
