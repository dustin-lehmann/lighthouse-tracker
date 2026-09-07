#!/usr/bin/env python3
"""
pi_receiver_example.py — REFERENCE ONLY, runs on the Raspberry Pi.

Shows how the Pi picks the survey up off the network. This file does NOT belong
to the Linux/SteamVR side and is not needed there; it documents the consumer end
of stream.py. The Pi would take base_A.in_world / base_B.in_A from each message
and relay them to the tracker PCBs over UART as SetWorldA(0x21) / SetBaseB(0x20)
frames (per firmware/communication/messages.h) — that UART step is intentionally
left out here.

    python3 pi_receiver_example.py --port 8051
"""
import argparse
import json
import socket


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8051)
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", args.port))
    print(f"Listening for survey on udp/{args.port} (Ctrl-C to stop)")

    while True:
        data, addr = sock.recvfrom(4096)
        try:
            msg = json.loads(data.decode())
        except ValueError:
            continue
        if msg.get("schema") != "vive-lighthouse-survey/1":
            continue
        A = msg["base_A"]["in_world"]      # -> SetWorldA on the tracker
        B_in_A = msg["base_B"]["in_A"]     # -> SetBaseB on the tracker
        print(f"from {addr[0]}  frame={msg['frame']} bases={msg['n_bases']}")
        if A:
            print(f"  SetWorldA  pos={A['pos_xyz']}  quat={A['quat_wxyz']}")
        if B_in_A:
            print(f"  SetBaseB   pos={B_in_A['pos_xyz']}  quat={B_in_A['quat_wxyz']}")
        # TODO(Pi): pack these into the 0xAA 0x55 framed MsgPose structs and write
        #           them to the tracker PCB over UART. See firmware messages.h.


if __name__ == "__main__":
    main()
