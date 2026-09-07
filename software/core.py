"""
core.py — shared geometry + I/O for the Lighthouse tracking tools.

Purpose
-------
On a Linux PC running SteamVR (with the null-HMD driver, see
example_default.vrsettings), read the poses of the Lighthouse base stations and
a reference Vive Tracker, then express the base-station poses in the *testbed*
frame using a tracker that is mounted at a known pose.

This module has NO SteamVR-specific math beyond reading the 3x4 pose matrices;
it is pure numpy geometry + config loading + the network payload format. The
runnable tools (calibration_app.py / discover.py / visualize.py / survey.py /
stream.py) import it.

Frames
------
  W        : SteamVR "standing universe" frame (arbitrary, set by room setup)
  testbed  : your physical testbed frame (defined by the mounted tracker)
  A, B     : Lighthouse base stations A and B (optical/device frames)
  tracker  : the reference Vive Tracker 2.0 mounted at a known testbed pose

Given from SteamVR:  T_W_A, T_W_B, T_W_tracker   (device -> W)
Given from config :  T_testbed_tracker            (the known mount pose)
We compute:
  T_testbed_W = T_testbed_tracker @ inv(T_W_tracker)     # the bridge
  T_testbed_A = T_testbed_W @ T_W_A                      # base A in testbed
  T_testbed_B = T_testbed_W @ T_W_B                      # base B in testbed
  T_A_B       = inv(T_W_A) @ T_W_B                        # base B relative to A

The streamer publishes these so the Raspberry Pi can later relay them to the
tracker PCBs over UART (Pi maps  base_A.in_world -> SetWorldA,
base_B.in_A -> SetBaseB). Nothing in this repo talks to the UART.

OpenVR uses a right-handed frame: +x right, +y up, -z forward, meters.
"""

import json
import math
import os
import time

import numpy as np


# --------------------------------------------------------------------------- #
# small helpers
# --------------------------------------------------------------------------- #
def as_str(x):
    """OpenVR string properties come back as bytes on some pyopenvr builds."""
    return x.decode("utf-8", "replace") if isinstance(x, (bytes, bytearray)) else x


def mat34_to_T(m):
    """Convert an OpenVR HmdMatrix34_t (m[i][j], i<3, j<4) to a 4x4 numpy matrix."""
    T = np.eye(4)
    for i in range(3):
        for j in range(4):
            T[i, j] = m[i][j]
    return T


def invert_T(T):
    R = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def mat_to_quat(R):
    """Rotation matrix -> unit quaternion (w, x, y, z), numerically robust."""
    m00, m01, m02 = R[0]
    m10, m11, m12 = R[1]
    m20, m21, m22 = R[2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2.0
        w, x, y, z = 0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        w, x, y, z = (m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        w, x, y, z = (m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        w, x, y, z = (m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def quat_to_mat(q):
    """Unit quaternion (w, x, y, z) -> 3x3 rotation matrix."""
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y)],
        [2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)],
    ])


def quat_pos_to_T(q, p):
    T = np.eye(4)
    T[:3, :3] = quat_to_mat(np.asarray(q, dtype=float))
    T[:3, 3] = np.asarray(p, dtype=float)
    return T


def T_to_quat_pos(T):
    """4x4 -> (quat wxyz, pos xyz) as plain python lists."""
    q = mat_to_quat(T[:3, :3])
    p = T[:3, 3]
    return [float(v) for v in q], [float(v) for v in p]


def average_T(Ts):
    """Average a list of 4x4 poses (translation mean + sign-aligned quat mean).

    Fine for a STATIC survey: hold everything still and average out the noise.
    """
    Ts = list(Ts)
    pos = np.mean([T[:3, 3] for T in Ts], axis=0)
    quats = np.array([mat_to_quat(T[:3, :3]) for T in Ts])
    ref = quats[0]
    for i in range(len(quats)):
        if np.dot(quats[i], ref) < 0:
            quats[i] = -quats[i]
    qm = quats.mean(axis=0)
    qm /= np.linalg.norm(qm)
    return quat_pos_to_T(qm, pos)


# --------------------------------------------------------------------------- #
# config
# --------------------------------------------------------------------------- #
DEFAULT_CONFIG = {
    # Tracking stack: "libsurvive" (pysurvive, no Steam, headless) or "openvr"
    # (SteamVR). libsurvive is the default; override per-run with --backend.
    "backend": "libsurvive",
    # SteamVR serials (LHB-xxxxxxxx for base stations, LHR-xxxxxxxx for trackers).
    # Run discover.py to read these off your hardware, then fill them in. If left
    # empty the tools fall back to discovery order and warn.
    "base_A_serial": "",
    "base_B_serial": "",
    "tracker_serial": "",
    # Pose of the reference tracker in the testbed frame (the known mount pose).
    # Leave as identity to get results in the raw SteamVR frame instead.
    "tracker_mount_in_testbed": {"quat_wxyz": [1, 0, 0, 0], "pos_xyz": [0, 0, 0]},
    # Where to publish the survey on the network (the Raspberry Pi listens here).
    "network": {"host": "255.255.255.255", "port": 8051,
                "broadcast": True, "rate_hz": 30.0},
    # Static-survey sampling.
    "survey": {"num_samples": 500, "sample_rate_hz": 120.0},
}


def load_config(path=None):
    cfg = json.loads(json.dumps(DEFAULT_CONFIG))  # deep copy
    # If no explicit --config is given, fall back to ./config.json when present,
    # so a deployed config (names, mount pose, network) applies without flags.
    if path is None and os.path.exists("config.json"):
        path = "config.json"
    if path:
        with open(path) as f:
            user = json.load(f)
        _deep_update(cfg, user)
    return cfg


def _deep_update(base, extra):
    for k, v in extra.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _deep_update(base[k], v)
        else:
            base[k] = v


def mount_T(cfg):
    m = cfg["tracker_mount_in_testbed"]
    return quat_pos_to_T(m["quat_wxyz"], m["pos_xyz"])


def mount_is_identity(cfg):
    return np.allclose(mount_T(cfg), np.eye(4))


# --------------------------------------------------------------------------- #
# device access (thin layer over triad_openvr)
# --------------------------------------------------------------------------- #
class Devices:
    """Resolves the two base stations + reference tracker and reads their poses.

    `v` is a triad_openvr.triad_openvr() instance.
    """

    def __init__(self, v, cfg):
        self.v = v
        self.cfg = cfg
        self.bases = []     # list of (name, serial) for tracking references
        self.trackers = []  # list of (name, serial) for generic trackers
        for name, dev in v.devices.items():
            serial = as_str(dev.get_serial())
            if name.startswith("tracking_reference"):
                self.bases.append((name, serial))
            elif name.startswith("tracker"):
                self.trackers.append((name, serial))
        self.bases.sort()
        self.trackers.sort()
        self.A = self._pick(self.bases, cfg["base_A_serial"], 0, "base A")
        self.B = self._pick(self.bases, cfg["base_B_serial"], 1, "base B")
        self.T = self._pick(self.trackers, cfg["tracker_serial"], 0, "tracker")

    def _pick(self, pool, serial, fallback_idx, label):
        if serial:
            for name, s in pool:
                if s == serial:
                    return name
            print(f"[warn] {label}: serial {serial!r} not found among {pool}")
            return None
        if len(pool) > fallback_idx:
            name = pool[fallback_idx][0]
            print(f"[warn] {label}: no serial configured, using {name} "
                  f"(serial {pool[fallback_idx][1]}). Set it in the config to be safe.")
            return name
        return None

    def serial(self, name):
        if not name:
            return None
        return as_str(self.v.devices[name].get_serial())

    def get_T(self, name, pose=None):
        """4x4 device->W pose, or None if the device is missing / pose invalid."""
        if not name or name not in self.v.devices:
            return None
        m = self.v.devices[name].get_pose_matrix(pose)
        return None if m is None else mat34_to_T(m)

    def sample_T(self, name, num_samples, rate_hz):
        """Collect up to num_samples valid poses and return their average (or None)."""
        if not name:
            return None
        interval = 1.0 / rate_hz
        Ts = []
        for _ in range(num_samples):
            t0 = time.time()
            T = self.get_T(name)
            if T is not None:
                Ts.append(T)
            dt = interval - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
        return average_T(Ts) if Ts else None


# --------------------------------------------------------------------------- #
# survey math + network payload
# --------------------------------------------------------------------------- #
def compute_survey(T_W_A, T_W_B, T_W_tracker, cfg):
    """Return (T_testbed_A, T_testbed_B, T_A_B, T_testbed_tracker_live, frame).

    Any of T_W_B / T_W_tracker may be None. If the tracker pose is missing we
    cannot bridge to the testbed and fall back to the raw SteamVR frame.
    """
    if T_W_tracker is not None and not mount_is_identity(cfg):
        T_testbed_W = mount_T(cfg) @ invert_T(T_W_tracker)
        frame = "testbed"
    else:
        T_testbed_W = np.eye(4)
        frame = "steamvr"
    T_tb_A = T_testbed_W @ T_W_A if T_W_A is not None else None
    T_tb_B = T_testbed_W @ T_W_B if T_W_B is not None else None
    T_A_B = (invert_T(T_W_A) @ T_W_B) if (T_W_A is not None and T_W_B is not None) else None
    T_tb_trk = T_testbed_W @ T_W_tracker if T_W_tracker is not None else None
    return T_tb_A, T_tb_B, T_A_B, T_tb_trk, frame


def _pose_dict(T):
    if T is None:
        return None
    q, p = T_to_quat_pos(T)
    return {"quat_wxyz": q, "pos_xyz": p}


def build_payload(T_tb_A, T_tb_B, T_A_B, T_tb_trk, frame, serial_A, serial_B):
    """The JSON message published on the network / written by the survey.

    The Pi maps:  base_A.in_world -> SetWorldA(0x21),  base_B.in_A -> SetBaseB(0x20).
    NOTE: base poses use OpenVR's base-station convention; if the firmware's
    "+Z optical axis" base frame differs, that fixed rotation must still be
    applied (determine it empirically). See README.
    """
    n_bases = sum(x is not None for x in (T_tb_A, T_tb_B))
    return {
        "schema": "vive-lighthouse-survey/1",
        "t": time.time(),
        "frame": frame,                 # "testbed" or "steamvr"
        "valid": T_tb_A is not None,
        "n_bases": n_bases,
        "base_A": {"serial": serial_A,
                   "in_world": _pose_dict(T_tb_A),
                   "in_A": _pose_dict(np.eye(4))},
        "base_B": {"serial": serial_B,
                   "in_world": _pose_dict(T_tb_B),
                   "in_A": _pose_dict(T_A_B)},
        "tracker": {"in_world": _pose_dict(T_tb_trk)},
    }
