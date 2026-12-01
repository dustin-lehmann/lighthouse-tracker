#!/usr/bin/env python3
"""
sweep_logger.py -- record the per-cycle Lighthouse measurements (MsgSweep).

The STM32 sends one MsgSweep (0x14) per Lighthouse V1 cycle: one base station
(role A/B), one rotor (axis 0/1), and for every diode the sweep was seen on the raw
timing dt (sweep centre - sync start, ticks of 10 ns) and the pulse width. The
ESP32 forwards these frames unchanged, together with MsgBaseCal (0x13, OOTX
factory calibration) and MsgStatus (0x11), as binary UDP datagrams to port 8054.

This tool receives that stream (or replays a recording), checks the CRC, unwraps
the 32-bit timer, and writes:

    <out>.bin           raw frames as received (replay with --replay)
    <out>_hits.csv      one row per diode hit
    <out>_basecal.json  latest OOTX calibration per base serial

Per hit:
    t_hit_s     = (t_sync + dt) / 1e8              (STM32 TIM2 time, s, unwrapped)
    angle_raw   = (dt - 400000) * 2*pi*60 / 1e8    (rad, nominal V1 geometry)
    angle_phase = angle_raw - phase[axis]          (rad, if the base's OOTX is known;
                                                    same as MsgAngles, full Gen-1
                                                    calibration is left to the solver)

Usage:
    python3 sweep_logger.py --esp 192.168.4.23 --out logs/static_01 --duration 600
    python3 sweep_logger.py --replay logs/static_01.bin --out logs/static_01_re
Without --esp the ESP32 broadcasts the stream; --esp makes it send to this PC
(any datagram to its survey port 8051 registers the sender).

Frame (firmware/communication/messages.h):
    0xAA 0x55 | type | len_lo len_hi | payload | crc8 (poly 0x07, init 0, over type..payload)
"""
import argparse
import csv
import json
import math
import socket
import struct
import sys
import time

SYNC0, SYNC1 = 0xAA, 0x55
MSG_STATUS, MSG_BASECAL, MSG_SWEEP = 0x11, 0x13, 0x14
FMT_SWEEP = "<IIBBBB5I5HH"          # MsgSweep, 44 B
FMT_BASECAL = "<IHBB10f"            # MsgBaseCal, 48 B
FMT_STATUS = "<III7fBBHII"          # MsgStatus, 52 B
assert struct.calcsize(FMT_SWEEP) == 44
assert struct.calcsize(FMT_BASECAL) == 48
assert struct.calcsize(FMT_STATUS) == 52

TICK_HZ = 100e6                     # TIM2, 10 ns
CENTER_TICKS = 400000               # 4000 us -> 0 rad
RAD_PER_TICK = 2 * math.pi * 60.0 / TICK_HZ
SWEEP_PORT, SURVEY_PORT = 8054, 8051
FLAG_NAMES = {0: "paired", 1: "phase", 2: "serial", 3: "tim5", 4: "dup"}


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class FrameParser:
    """Byte-stream parser; tolerant to garbage between frames."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data):
        self.buf += data
        out = []
        b = self.buf
        while True:
            i = b.find(bytes((SYNC0, SYNC1)))
            if i < 0:
                del b[:max(0, len(b) - 1)]
                break
            if i > 0:
                del b[:i]
            if len(b) < 5:
                break
            ftype, ln = b[2], b[3] | (b[4] << 8)
            if ln > 512:                         # not a frame header, resync
                del b[:1]
                continue
            if len(b) < 6 + ln:
                break
            payload = bytes(b[5:5 + ln])
            if crc8(b[2:5 + ln]) == b[5 + ln]:
                out.append((ftype, payload))
                del b[:6 + ln]
            else:
                self.crc_errors += 1
                del b[:1]
        return out


class Unwrapper:
    """32-bit tick counter -> monotonic int64 (accepts small backward steps)."""

    def __init__(self):
        self.last = None
        self.last_full = 0

    def __call__(self, t):
        if self.last is not None:
            d = (t - self.last) & 0xFFFFFFFF
            if d >= 0x80000000:                  # backwards (out-of-order block)
                d -= 1 << 32
            full = self.last_full + d
        else:
            full = t
        self.last, self.last_full = t, full
        return full


class Logger:
    def __init__(self, out):
        self.out = out
        self.raw = open(out + ".bin", "wb") if out else None
        self.hits_f = open(out + "_hits.csv", "w", newline="") if out else None
        self.hits = csv.writer(self.hits_f) if self.hits_f else None
        if self.hits:
            self.hits.writerow(["t_hit_s", "t_sync_ticks", "seq", "serial", "role", "axis", "diode",
                                "dt_ticks", "width_us", "angle_raw_rad", "angle_phase_rad", "flags"])
        self.parser = FrameParser()
        self.unwrap = Unwrapper()
        self.cal = {}                            # serial -> dict
        self.last_seq = None
        self.seq_gaps = 0
        self.blocks = 0
        self.hits_n = 0
        self.per_key = {}                        # (role, axis) -> blocks in this second
        self.status = None

    def feed(self, data):
        if self.raw:
            self.raw.write(data)
        for ftype, payload in self.parser.feed(data):
            if ftype == MSG_SWEEP and len(payload) == 44:
                self.on_sweep(struct.unpack(FMT_SWEEP, payload))
            elif ftype == MSG_BASECAL and len(payload) == 48:
                v = struct.unpack(FMT_BASECAL, payload)
                f = v[4:]
                self.cal[v[0]] = {
                    "serial": f"{v[0]:08X}", "fw_version": v[1], "mode": v[2],
                    "role": {0: "A", 1: "B"}.get(v[3]),
                    "phase": f[0:2], "tilt": f[2:4], "curve": f[4:6],
                    "gibphase": f[6:8], "gibmag": f[8:10]}
            elif ftype == MSG_STATUS and len(payload) == 52:
                self.status = struct.unpack(FMT_STATUS, payload)

    def on_sweep(self, v):
        t_sync, serial, role, axis, valid, flags = v[0:6]
        dts, widths, seq = v[6:11], v[11:16], v[16]
        if self.last_seq is not None:
            gap = (seq - self.last_seq - 1) & 0xFFFF
            if gap < 0x8000:
                self.seq_gaps += gap
        self.last_seq = seq
        self.blocks += 1
        self.per_key[(role, axis)] = self.per_key.get((role, axis), 0) + 1
        t_full = self.unwrap(t_sync)
        cal = self.cal.get(serial)
        flag_str = "|".join(n for b, n in FLAG_NAMES.items() if flags >> b & 1)
        for i in range(5):
            if not (valid >> i) & 1:
                continue
            self.hits_n += 1
            dt = dts[i]
            a_raw = (dt - CENTER_TICKS) * RAD_PER_TICK
            a_ph = a_raw - cal["phase"][axis] if cal else float("nan")
            if self.hits:
                self.hits.writerow([f"{(t_full + dt) / TICK_HZ:.8f}", t_full, seq, f"{serial:08X}",
                                    "AB"[role], axis, i, dt, widths[i] / 10.0,
                                    f"{a_raw:.7f}", f"{a_ph:.7f}", flag_str])

    def report(self, dt_s):
        keys = " ".join(f"{'AB'[r]}{a}:{n / dt_s:5.1f}" for (r, a), n in sorted(self.per_key.items()))
        st = ""
        if self.status:
            s = self.status
            st = f"  stm32 txdrop={s[-1]} edgedrop={s[-2]}"
        print(f"blocks/s [{keys}]  total {self.blocks}  hits {self.hits_n}  "
              f"seq gaps {self.seq_gaps}  crc err {self.parser.crc_errors}  "
              f"bases {len(self.cal)}{st}", flush=True)
        self.per_key = {}

    def close(self):
        for f in (self.raw, self.hits_f):
            if f:
                f.close()
        if self.out:
            with open(self.out + "_basecal.json", "w") as f:
                json.dump(list(self.cal.values()), f, indent=2)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", help="output prefix (writes .bin, _hits.csv, _basecal.json)")
    ap.add_argument("--port", type=int, default=SWEEP_PORT, help="UDP port to listen on (default 8054)")
    ap.add_argument("--esp", help="ESP32 IP: register this PC as receiver (else broadcast)")
    ap.add_argument("--duration", type=float, default=0, help="stop after N seconds (0 = Ctrl-C)")
    ap.add_argument("--replay", help="parse a recorded .bin instead of listening")
    args = ap.parse_args()

    log = Logger(args.out)
    if args.replay:
        with open(args.replay, "rb") as f:
            log.feed(f.read())
        log.report(1.0)
        log.close()
        return

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", args.port))
    sock.settimeout(0.2)
    print(f"listening on UDP :{args.port}" + (f", registering with ESP32 {args.esp}" if args.esp else ""))
    t0 = last_rep = last_hello = time.time()
    try:
        while not args.duration or time.time() - t0 < args.duration:
            now = time.time()
            if args.esp and now - last_hello > 2.0:
                sock.sendto(b'{"schema":"vive-tracker-hello/1"}', (args.esp, SURVEY_PORT))
                last_hello = now
            try:
                data, _ = sock.recvfrom(4096)
                log.feed(data)
            except socket.timeout:
                pass
            if now - last_rep >= 1.0:
                log.report(now - last_rep)
                last_rep = now
    except KeyboardInterrupt:
        pass
    finally:
        log.close()
        if args.out:
            print(f"wrote {args.out}.bin, {args.out}_hits.csv, {args.out}_basecal.json")


if __name__ == "__main__":
    sys.exit(main())
