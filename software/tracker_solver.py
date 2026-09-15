#!/usr/bin/env python3
"""
tracker_solver.py — PC-side lighthouse solver + web view (hivetracker-style).

Architecture (matches hivetracker / libsurvive): the STM32 only DECODES angles
and streams them; the host solves. This program:

  * hears the base-station survey   (UDP :8051, "vive-lighthouse-survey/1")
        -> base A / base B poses in the TESTBED frame,
  * hears the tracker's raw bearings(UDP :8052, "vive-tracker-angles/1",
        forwarded by the ESP32) -> per-diode sweep angles,
  * TRIANGULATES each photodiode (closest point of the two bases' rays) — the
        robust, well-conditioned method, no coupled PnP / base-B extrinsic,
  * RIGID-FITS the known sensor cross (Kabsch) to the triangulated points to get
        full pose (position + orientation), with a fallback to position-only,
  * smooths, optionally BROADCASTS the pose (UDP, "vive-tracker-pose/1"), and
  * serves a live 3D web view at http://<host>:8556 (testbed frame).

No command-line args — edit CONFIG below, then Run from PyCharm. Run it on the PC
that publishes the survey (the ESP32 sends angles back to the survey sender).
"""
import json
import os
import select
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import core as sl

# LOCKED convention (-1, 1, -1, False) B-A



# --- CONFIG (edit here) -----------------------------------------------------
SURVEY_PORT = 8051        # base-station survey (calibration app Publish)
ANGLES_PORT = 8052        # raw bearings forwarded by the ESP32
WEB_PORT    = 8556        # this app's web view (calibration_app uses 8555)
SMOOTH      = 0.35        # low-pass factor (0=frozen .. 1=no smoothing)
GAP_DIODE   = 0.08        # keep a diode only if its two rays meet within this (m)
MIN_DIODES  = 2           # need this many good diodes for a position fix
# CONVENTION LOCK: the angle convention is a FIXED property of the system, but a
# pure smallest-gap search can lock onto a mirror solution at some geometries.
# Put the tracker at a known testbed point and set LOCK_REF_POS to it: the solver
# picks the convention whose position MATCHES that point (not just smallest gap),
# locks it, and uses it everywhere after. Set None to fall back to gap-only search.
# LOCK_REF_POS = [1.5, 1.5, 0]      # e.g. [1.5, 1.5, 0.0]
LOCK_REF_POS = None
LOCK_REF_TOL = 0.30       # only lock if a candidate lands within this of LOCK_REF_POS (m)
# Once a run prints e.g. "LOCKED convention (-1, 1, -1, False) B-A", hardcode it here
# to skip the ref-pos step entirely. Format: (sign_conv_tuple, "A-B" or "B-A").
LOCK_CONV = ((-1, -1, -1, False), "B-A")  # the convention that matched the ref position
# LOCK_CONV = None
BROADCAST       = False           # broadcast the solved pose on the network?
BROADCAST_HOST  = "255.255.255.255"
BROADCAST_PORT  = 8053
VIZ_CFG_PATH = "viz_config.yaml"

# --- Gen-1 angle calibration (applied on the PC, libsurvive model) ----------
# Removes the per-base distortion (phase already removed by the STM32; we re-add
# it and undo the full tilt/curve/gibbous). Per-base factory cal, keyed by OOTX
# serial (matches the STM32's streamed serialA/serialB). Each value is [rotor0, rotor1].
# LIVE values arrive from the tracker ("vive-tracker-basecal/1", decoded from each
# base's own OOTX stream) and replace these entries; the table below (pulled from
# libsurvive's config on rivendell) is only a fallback until a base has been heard.
APPLY_CALIB = True        # set False to compare against phase-only
MEAS_SIGN   = -1.0         # firmware sweep-angle sign vs libsurvive; flip to -1.0 if gap worsens
CALIB = {
    3926800841: {"phase": [0.037933349609, 0.043975830078], "tilt": [-0.005493219315, -0.000739097730],
                 "curve": [0.003200531006, -0.003698348999], "gibpha": [1.835937500000, 0.645996093750],
                 "gibmag": [0.015098571777, -0.006492614746]},
    4188990644: {"phase": [0.046630859375, 0.023910522461], "tilt": [-0.001534463179, 0.003574386560],
                 "curve": [-0.000489711761, -0.002319335938], "gibpha": [3.007812500000, -0.384277343750],
                 "gibmag": [0.004795074463, -0.005516052246]},
}

# Photodiode positions in the tracker BODY frame (m), index = sensor.
SENSOR_BODY = np.array([[0.026, 0, 0], [0, 0.026, 0], [0, -0.026, 0],
                        [-0.026, 0, 0], [0, 0, 0]], float)

# Angle->direction conventions to search: (sx, sy, sz, swap). Same for both bases.
CONVS = [(sx, sy, sz, sw)
         for sx in (1, -1) for sy in (1, -1) for sz in (1, -1) for sw in (False, True)]

_state = {"pose": None, "diodes": {}, "bases": {}, "status": {}, "t": 0.0}
_lock = threading.Lock()
_smooth = {"pos": None, "quat": None}
_locked = {"conv": None}        # (sign_conv, swapAB) once the convention is locked
_diag = {}                      # last-frame per-diode breakdown (for the 1 Hz diagnostic)
_diag_t = 0.0
if LOCK_CONV is not None:       # hardcoded convention -> skip the ref-pos search
    _sc, _pair = LOCK_CONV
    _locked["conv"] = (tuple(_sc), _pair == "B-A")


# --- geometry ---------------------------------------------------------------
def ray_dir(R_wb, a0, a1, conv):
    sx, sy, sz, sw = conv
    if sw:
        a0, a1 = a1, a0
    d = np.array([sx * np.tan(a0), sy * np.tan(a1), float(sz)])
    n = np.linalg.norm(d)
    return R_wb @ (d / (n if n else 1.0))


def closest_point(o1, d1, o2, d2):
    b = float(d1 @ d2)
    w0 = o1 - o2
    dd = float(d1 @ w0)
    ee = float(d2 @ w0)
    den = 1.0 - b * b
    if abs(den) < 1e-9:
        return None, 0.0, 0.0, 1e9
    s1 = (b * ee - dd) / den
    s2 = (ee - b * dd) / den
    P = o1 + s1 * d1
    Q = o2 + s2 * d2
    return 0.5 * (P + Q), s1, s2, float(np.linalg.norm(P - Q))


def kabsch(src, tgt):
    """Rigid R,t (body->world) fitting src(body) onto tgt(world). Proper rotation."""
    cs, ct = src.mean(0), tgt.mean(0)
    H = (src - cs).T @ (tgt - ct)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return R, ct - R @ cs


def pose_to_Rt(d):
    return sl.quat_to_mat(np.asarray(d["quat_wxyz"], float)), np.asarray(d["pos_xyz"], float)


# --- solve ------------------------------------------------------------------
def triangulate_all(bases, msg):
    """Return (diode_pts {i: xyz}, mean_gap, conv) in testbed frame, or (None, gap, conv).

    For each convention, triangulate every visible diode and keep only those whose
    rays meet (in front of both bases). Pick the convention that triangulates the
    MOST diodes well (tie-break: smallest mean gap) — so a single noisy diode can't
    poison the choice. Then drop diodes worse than GAP_DIODE.
    """
    RA, oA = bases["A"]
    RB, oB = bases["B"]
    haveA, haveB = msg["haveA"], msg["haveB"]
    diodes = [i for i in range(5) if (haveA >> i) & 1 and (haveB >> i) & 1]
    if not diodes:
        return None, None, None

    def attempt(conv, swapAB):
        # swapAB: pair base A's POSE with base B's ANGLES and vice versa. libsurvive's
        # LH0/LH1 naming can flip between sessions, so we resolve the pairing by geometry.
        out = {}                                   # i -> (point, gap) for in-front diodes
        for i in diodes:
            angA = (msg["aB0"][i], msg["aB1"][i]) if swapAB else (msg["aA0"][i], msg["aA1"][i])
            angB = (msg["aA0"][i], msg["aA1"][i]) if swapAB else (msg["aB0"][i], msg["aB1"][i])
            dA = ray_dir(RA, angA[0], angA[1], conv)
            dB = ray_dir(RB, angB[0], angB[1], conv)
            p, s1, s2, gap = closest_point(oA, dA, oB, dB)
            if p is not None and s1 > 0 and s2 > 0:
                out[i] = (p, gap)
        return out

    def centroid(out):
        good = [p for p, g in out.values() if g < GAP_DIODE] or [p for p, g in out.values()]
        return np.mean(good, axis=0)

    # Candidate space: the locked convention only, else all conv x pairing.
    cands = [_locked["conv"]] if _locked["conv"] else \
            [(c, sw) for sw in (False, True) for c in CONVS]
    scored = []                                    # (conv, swapAB, out)
    for (c, sw) in cands:
        out = attempt(c, sw)
        if out:
            scored.append((c, sw, out))
    if not scored:
        return None, None, None

    if _locked["conv"]:                            # locked: use it as-is
        c, sw, out = scored[0]
    elif LOCK_REF_POS is not None:                 # lock to the convention matching the known point
        ref = np.asarray(LOCK_REF_POS, float)
        c, sw, out = min(scored, key=lambda t: float(np.linalg.norm(centroid(t[2]) - ref)))
        if float(np.linalg.norm(centroid(out) - ref)) <= LOCK_REF_TOL:
            _locked["conv"] = (c, sw)
            print(f"LOCKED convention {c} {'B-A' if sw else 'A-B'} "
                  f"(matched ref {LOCK_REF_POS} to {np.round(centroid(out), 3)})")
    else:                                          # gap-only (ambiguous — can mirror)
        def score(out):
            return (sum(1 for _, g in out.values() if g < GAP_DIODE),
                    -float(np.mean([g for _, g in out.values()])))
        c, sw, out = max(scored, key=lambda t: score(t[2]))

    conv = f"{c} {'B-A' if sw else 'A-B'}"
    mean_gap = float(np.mean([g for _, g in out.values()]))
    pts = {i: p for i, (p, g) in out.items() if g < GAP_DIODE}
    _diag["both"] = diodes                                       # firmware: both bases, both axes
    _diag["gaps"] = {i: round(g * 1000, 1) for i, (p, g) in out.items()}  # in-front diodes' gaps (mm)
    _diag["used"] = sorted(pts)                                  # kept (gap < GAP_DIODE)
    if len(pts) < MIN_DIODES:
        return None, mean_gap, conv                # report the gap so the UI can show why
    return pts, float(np.mean([out[i][1] for i in pts])), conv


# --- Gen-1 distortion correction (libsurvive forward model + damped inverse) --
def _reproject_axis(v, o, Z, phase, tilt, curve, gibpha, gibmag):
    ang = np.pi / 2 - np.arctan2(v, Z)
    mag = np.hypot(v, Z)
    ang -= phase
    s = tilt * o / mag if mag > 1e-9 else 0.0
    s = max(-1.0, min(1.0, s))
    ang -= np.arcsin(s)
    ang -= np.cos(gibpha + ang) * gibmag
    oa = np.arctan2(o, Z)
    ang += curve * oa * oa
    return ang - np.pi / 2


def correct_pair(s0, s1, cal):
    """STM32 phase-only angles (s0,s1) for one base -> undistorted bearings (b0,b1)."""
    r0, r1 = 0, 1
    raw0 = s0 + cal["phase"][r0]            # re-add phase the STM32 removed
    raw1 = s1 + cal["phase"][r1]
    m0 = MEAS_SIGN * raw0
    m1 = MEAS_SIGN * raw1
    c0 = (cal["phase"][r0], cal["tilt"][r0], cal["curve"][r0], cal["gibpha"][r0], cal["gibmag"][r0])
    c1 = (cal["phase"][r1], cal["tilt"][r1], cal["curve"][r1], cal["gibpha"][r1], cal["gibmag"][r1])
    bx, by = -m0, m1
    for _ in range(12):                     # damped fixed-point on the forward model
        bx = max(-1.4, min(1.4, bx)); by = max(-1.4, min(1.4, by))
        px = _reproject_axis(np.tan(bx),  np.tan(by), 1.0, *c0)
        py = _reproject_axis(-np.tan(by), np.tan(bx), 1.0, *c1)
        bx += 0.7 * (px - m0)
        by -= 0.7 * (py - m1)
    return bx, by


def update_calibration(msg):
    """Take a base's OOTX factory calibration from the tracker (replaces CALIB entry)."""
    try:
        serial = int(msg["serial"], 16)
        cal = {k: [float(msg[k][0]), float(msg[k][1])] for k in ("phase", "tilt", "curve", "gibpha", "gibmag")}
    except (KeyError, ValueError, TypeError, IndexError):
        return
    if CALIB.get(serial) != cal:
        src = "updated" if serial in CALIB else "new"
        CALIB[serial] = cal
        print(f"calibration {src} from OOTX: base {serial:08X} role={msg.get('role', '?')} mode={msg.get('mode')}")


def apply_calibration(msg):
    """Return a copy of msg with aA*/aB* replaced by distortion-corrected bearings."""
    if not APPLY_CALIB:
        return msg
    try:
        calA = CALIB.get(int(msg.get("serialA", "0"), 16))
        calB = CALIB.get(int(msg.get("serialB", "0"), 16))
    except (ValueError, TypeError):
        return msg
    if calA is None and calB is None:
        return msg
    m = dict(msg)
    m["aA0"], m["aA1"] = list(msg["aA0"]), list(msg["aA1"])
    m["aB0"], m["aB1"] = list(msg["aB0"]), list(msg["aB1"])
    for i in range(5):
        if calA is not None:
            m["aA0"][i], m["aA1"][i] = correct_pair(msg["aA0"][i], msg["aA1"][i], calA)
        if calB is not None:
            m["aB0"][i], m["aB1"][i] = correct_pair(msg["aB0"][i], msg["aB1"][i], calB)
    return m


def solve(msg):
    with _lock:
        bases = dict(_state["bases"])
    if "A" not in bases or "B" not in bases:
        return
    msg = apply_calibration(msg)
    pts, gap, conv = triangulate_all(bases, msg)
    now = time.time()
    global _diag_t                                  # 1 Hz: where each diode is lost
    if now - _diag_t > 1.0:
        _diag_t = now
        hA = [i for i in range(5) if (msg["haveA"] >> i) & 1]
        hB = [i for i in range(5) if (msg["haveB"] >> i) & 1]
        print(f"diodes  fw_A={hA} fw_B={hB}  both={_diag.get('both')}  "
              f"gaps_mm={_diag.get('gaps')}  used={_diag.get('used')}  conv={conv}")
    if pts is None:
        with _lock:
            _state["status"] = {"ok": False, "reason": "no intersection / gap too big",
                                "gap_mm": round(gap * 1000, 1) if gap and gap < 1e6 else None,
                                "n": 0, "haveSurvey": True}
            _state["t"] = now
        return

    idx = sorted(pts)
    tgt = np.array([pts[i] for i in idx])
    src = SENSOR_BODY[idx]
    pose = None
    if len(idx) >= 3:                                   # full pose via rigid fit
        R, t = kabsch(src, tgt)
        rms = float(np.sqrt(np.mean(np.sum((src @ R.T + t - tgt) ** 2, axis=1))))
        pos, quat = t.copy(), sl.mat_to_quat(R)
    else:                                               # position-only fallback
        # body origin (S4) estimate: shift each diode by -R*body ... but no R yet,
        # so just report the centroid of triangulated points.
        pos, quat, rms = tgt.mean(0), np.array([1.0, 0, 0, 0]), 0.0

    # smoothing (low-pass on position; sign-aligned lerp on quaternion)
    global _smooth
    if _smooth["pos"] is None:
        _smooth["pos"], _smooth["quat"] = pos.copy(), quat.copy()
    else:
        _smooth["pos"] = (1 - SMOOTH) * _smooth["pos"] + SMOOTH * pos
        q0 = _smooth["quat"]
        if float(q0 @ quat) < 0:
            quat = -quat
        qm = (1 - SMOOTH) * q0 + SMOOTH * quat
        _smooth["quat"] = qm / (np.linalg.norm(qm) or 1.0)
    sp, sq = _smooth["pos"], _smooth["quat"]

    with _lock:
        _state["diodes"] = {i: [round(float(c), 4) for c in pts[i]] for i in idx}
        _state["pose"] = {"pos": [round(float(c), 4) for c in sp],
                          "quat": [round(float(c), 5) for c in sq]}
        _state["status"] = {"ok": True, "n": len(idx), "gap_mm": round(gap * 1000, 1),
                            "rms_mm": round(rms * 1000, 1), "conv": conv,
                            "oriented": len(idx) >= 3, "haveSurvey": True}
        _state["t"] = now


# --- network in (survey + angles) ------------------------------------------
def net_thread():
    s_sv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s_sv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s_sv.bind(("", SURVEY_PORT))
    s_an = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s_an.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s_an.bind(("", ANGLES_PORT))
    print(f"listening: survey udp/{SURVEY_PORT}, angles udp/{ANGLES_PORT}")
    while True:
        r, _, _ = select.select([s_sv, s_an], [], [])
        for s in r:
            try:
                data, _ = s.recvfrom(8192)
                msg = json.loads(data.decode())
            except (ValueError, OSError):
                continue
            sch = msg.get("schema")
            if sch == "vive-lighthouse-survey/1":
                A = msg.get("base_A", {}).get("in_world")
                B = msg.get("base_B", {}).get("in_world")
                with _lock:
                    if A:
                        _state["bases"]["A"] = pose_to_Rt(A)
                    if B:
                        _state["bases"]["B"] = pose_to_Rt(B)
            elif sch == "vive-tracker-angles/1":
                solve(msg)
            elif sch == "vive-tracker-basecal/1":
                update_calibration(msg)


# --- network out (optional pose broadcast) ----------------------------------
def broadcast_thread():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    while True:
        time.sleep(1.0 / 30)
        with _lock:
            pose, st = _state["pose"], _state["status"]
        if not (pose and st.get("ok")):
            continue
        payload = {"schema": "vive-tracker-pose/1", "t": time.time(),
                   "pos_xyz": pose["pos"], "quat_wxyz": pose["quat"],
                   "n_diodes": st["n"], "rms_mm": st.get("rms_mm"),
                   "oriented": st.get("oriented", False)}
        try:
            sock.sendto(json.dumps(payload).encode(), (BROADCAST_HOST, BROADCAST_PORT))
        except OSError:
            pass


# --- web view ---------------------------------------------------------------
def load_viz_cfg():
    cfg = {"testbed": {"size": [3.0, 3.0], "origin": [0.0, 0.0]}, "grid": 0.5}
    try:
        import yaml
        with open(VIZ_CFG_PATH) as f:
            user = yaml.safe_load(f) or {}
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
    except Exception:
        pass
    return {"testbed": cfg["testbed"], "grid": cfg.get("grid", 0.5)}


def snapshot():
    with _lock:
        bases = {k: {"pos": [round(float(c), 4) for c in t],
                     "ax": [round(float(R[i, 0]), 4) for i in range(3)],
                     "ay": [round(float(R[i, 1]), 4) for i in range(3)],
                     "az": [round(float(R[i, 2]), 4) for i in range(3)]}
                 for k, (R, t) in _state["bases"].items()}
        return {"pose": _state["pose"], "diodes": _state["diodes"], "bases": bases,
                "status": _state["status"], "age": round(time.time() - _state["t"], 2)}


HTML = r"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tracker solver</title><style>
:root{color-scheme:dark}*{box-sizing:border-box}html,body{height:100%;margin:0}
body{background:#0d1117;color:#c9d1d9;font-family:ui-monospace,Menlo,Consolas,monospace;
     font-size:13px;display:flex;flex-direction:column;overflow:hidden}
header{height:46px;flex:0 0 auto;display:flex;align-items:center;gap:14px;padding:0 16px;
       background:#161b22;border-bottom:1px solid #30363d}
header h1{font-size:14px;margin:0;letter-spacing:.5px}
.badge{font-size:12px;font-weight:700;padding:4px 10px;border-radius:18px;border:1px solid #30363d;background:#21262d}
.b-ok{background:#0f5132;color:#3fb950;border-color:#238636}
.b-bad{background:#3d1f24;color:#f85149;border-color:#6e2530}
.b-warn{background:#3d2c12;color:#d29922;border-color:#9e6a03}
.sp{flex:1}.chk{color:#9da7b1;display:flex;gap:5px;align-items:center}
main{flex:1;display:flex;min-height:0}
aside{width:300px;flex:0 0 auto;background:#0f141a;border-right:1px solid #30363d;overflow-y:auto;padding:14px}
aside h2{font-size:11px;text-transform:uppercase;letter-spacing:.6px;color:#7d8794;margin:14px 0 6px;border-bottom:1px solid #21262d;padding-bottom:4px}
aside h2:first-child{margin-top:0}
table{border-collapse:collapse;width:100%;font-size:12px}td{padding:2px 4px}
td.k{color:#8b949e}td.v{text-align:right;color:#e6edf3;font-weight:600}
.stage{flex:1;position:relative;min-width:0}canvas{position:absolute;inset:0;width:100%;height:100%}
.hint{position:absolute;left:10px;bottom:8px;font-size:11px;color:#56606b;pointer-events:none}
</style></head><body>
<header><h1>TRACKER SOLVER</h1>
  <span id="badge" class="badge b-bad">no data</span>
  <span class="sp"></span>
  <label class="chk"><input type="checkbox" id="showFrame" checked> testbed frame</label>
</header>
<main>
  <aside>
    <h2>Pose (testbed)</h2><table><tbody id="pose"></tbody></table>
    <h2>Solve</h2><table><tbody id="solve"></tbody></table>
    <h2>Diodes (testbed)</h2><table><tbody id="diodes"></tbody></table>
  </aside>
  <div class="stage"><canvas id="c"></canvas><div class="hint">drag orbit · scroll zoom</div></div>
</main>
<script>
const CFG=__VIZCFG__;const $=id=>document.getElementById(id);
const AXC=["#ff6b6b","#69db7c","#4dabf7"],BORDER="#2f81f7";
let view={yaw:-0.7,pitch:0.6,zoom:1},S=null;
function quatToR(q){let[w,x,y,z]=q;const n=Math.hypot(w,x,y,z)||1;w/=n;x/=n;y/=n;z/=n;
  return[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
         [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];}
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>{const n=Math.hypot(a[0],a[1],a[2])||1;return[a[0]/n,a[1]/n,a[2]/n];};
function euler(q){const R=quatToR(q),d=180/Math.PI;
  return[Math.atan2(R[1][0],R[0][0])*d,Math.asin(-Math.max(-1,Math.min(1,R[2][0])))*d,Math.atan2(R[2][1],R[2][2])*d];}
function camBasis(y,p){const f=[-Math.cos(p)*Math.cos(y),-Math.cos(p)*Math.sin(y),-Math.sin(p)];
  const r=norm(cross(f,[0,0,1]));return{right:r,up:cross(r,f),fwd:f};}
function fix(v,n){return(v==null||isNaN(v))?"—":(+v).toFixed(n);}
function row(k,v){return`<tr><td class="k">${k}</td><td class="v">${v}</td></tr>`;}

function draw(){const cv=$("c"),g=cv.getContext("2d"),W=cv.width,H=cv.height;
  g.fillStyle="#0a0e13";g.fillRect(0,0,W,H);
  const o=CFG.testbed.origin,s=CFG.testbed.size,gs=CFG.grid;
  const c=[o[0]+s[0]/2,o[1]+s[1]/2,0.5],span=Math.max(s[0],s[1],2)+1;
  const scale=(Math.min(W,H)-60)/span*view.zoom,B=camBasis(view.yaw,view.pitch);
  const P2=p=>{const d=sub(p,c);return[W/2+dot(d,B.right)*scale,H/2-dot(d,B.up)*scale];};
  const ln=(a,b,col,w)=>{const A=P2(a),Bp=P2(b);g.strokeStyle=col;g.lineWidth=w||1;
    g.beginPath();g.moveTo(A[0],A[1]);g.lineTo(Bp[0],Bp[1]);g.stroke();};
  if($("showFrame").checked){           // testbed floor + border
    const x0=o[0],y0=o[1],x1=o[0]+s[0],y1=o[1]+s[1];
    for(let x=x0;x<=x1+1e-6;x+=gs)ln([x,y0,0],[x,y1,0],"#161d26",1);
    for(let y=y0;y<=y1+1e-6;y+=gs)ln([x0,y,0],[x1,y,0],"#161d26",1);
    [[x0,y0],[x1,y0],[x1,y1],[x0,y1],[x0,y0]].reduce((pa,pb)=>{ln([pa[0],pa[1],0],[pb[0],pb[1],0],BORDER,2);return pb;});
    ln([0,0,0],[0.3,0,0],"#ff6b6b",2);ln([0,0,0],[0,0.3,0],"#69db7c",2);ln([0,0,0],[0,0,0.3],"#4dabf7",2);
    if(S)for(const k in S.bases){const b=S.bases[k];const L=0.3;
      [["ax",AXC[0]],["ay",AXC[1]],["az",AXC[2]]].forEach(([a,col])=>
        ln(b.pos,[b.pos[0]+L*b[a][0],b.pos[1]+L*b[a][1],b.pos[2]+L*b[a][2]],col,2));
      const q=P2(b.pos);g.fillStyle="#8b949e";g.beginPath();g.arc(q[0],q[1],4,0,7);g.fill();
      g.fillStyle="#8b949e";g.font="11px monospace";g.fillText("LH"+k,q[0]+6,q[1]-6);}
  }
  if(S&&S.diodes)for(const i in S.diodes){const p=S.diodes[i],q=P2(p);
    g.fillStyle="#e879f9";g.beginPath();g.arc(q[0],q[1],3,0,7);g.fill();}
  if(S&&S.pose){const p=S.pose.pos,R=quatToR(S.pose.quat),L=0.25;
    if(S.status&&S.status.oriented)[0,1,2].forEach(a=>
      ln(p,[p[0]+L*R[0][a],p[1]+L*R[1][a],p[2]+L*R[2][a]],AXC[a],3));
    const q=P2(p);g.fillStyle=(S.status&&S.status.ok)?"#3fb950":"#d29922";
    g.beginPath();g.arc(q[0],q[1],6,0,7);g.fill();
    g.fillStyle="#e6edf3";g.font="12px monospace";g.fillText(`(${fix(p[0],2)}, ${fix(p[1],2)}, ${fix(p[2],2)})`,q[0]+9,q[1]-8);}
}
function render(){const st=S&&S.status||{};
  const b=$("badge");
  if(!S||!S.pose||S.age>1){b.className="badge b-bad";b.textContent="no fix";}
  else if(st.ok){b.className="badge b-ok";b.textContent=(st.oriented?"6-DoF":"position")+" · "+st.n+" diodes";}
  else{b.className="badge b-warn";b.textContent=st.reason||"no fix";}
  let p="";
  if(S&&S.pose){const e=euler(S.pose.quat);
    p+=row("pos x/y/z",`${fix(S.pose.pos[0],3)} / ${fix(S.pose.pos[1],3)} / ${fix(S.pose.pos[2],3)} m`);
    if(st.oriented){p+=row("quat wxyz",S.pose.quat.map(v=>fix(v,3)).join(" "));
      p+=row("yaw/pitch/roll",`${fix(e[0],1)} / ${fix(e[1],1)} / ${fix(e[2],1)} °`);}
    else p+=row("orientation","(need ≥3 diodes)");}
  else p+=row("status","waiting…");
  $("pose").innerHTML=p;
  $("solve").innerHTML=row("diodes used",st.n||0)+row("ray gap",st.gap_mm!=null?st.gap_mm+" mm":"—")+
    row("fit rms",st.rms_mm!=null?st.rms_mm+" mm":"—")+row("convention",st.conv||"—")+
    row("survey",st.haveSurvey?"yes":"NO (publish!)")+row("age",(S?S.age:"—")+" s");
  let d="";if(S&&S.diodes)for(const i in S.diodes){const v=S.diodes[i];
    d+=row("S"+i,`${fix(v[0],3)}, ${fix(v[1],3)}, ${fix(v[2],3)}`);}
  $("diodes").innerHTML=d||row("—","no diodes");
  draw();
}
function fit(){const cv=$("c"),w=cv.clientWidth|0,h=cv.clientHeight|0;
  if(w&&(cv.width!==w||cv.height!==h)){cv.width=w;cv.height=h;}draw();}
window.addEventListener("resize",fit);
const cv=$("c");let drag=false,lx=0,ly=0;
cv.addEventListener("mousedown",e=>{drag=true;lx=e.clientX;ly=e.clientY;});
window.addEventListener("mouseup",()=>drag=false);
window.addEventListener("mousemove",e=>{if(!drag)return;view.yaw-=(e.clientX-lx)*0.01;
  view.pitch=Math.max(-1.5,Math.min(1.5,view.pitch+(e.clientY-ly)*0.01));lx=e.clientX;ly=e.clientY;draw();});
cv.addEventListener("wheel",e=>{e.preventDefault();view.zoom=Math.max(0.2,Math.min(4,view.zoom*(e.deltaY<0?1.1:0.9)));draw();},{passive:false});
$("showFrame").onchange=draw;
const es=new EventSource("/stream");
es.onmessage=ev=>{S=JSON.parse(ev.data);render();};
fit();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = HTML.replace("__VIZCFG__", json.dumps(load_viz_cfg())).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            try:
                while True:
                    self.wfile.write(("data: " + json.dumps(snapshot()) + "\n\n").encode())
                    self.wfile.flush()
                    time.sleep(0.04)
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_response(404)
            self.end_headers()


def main():
    threading.Thread(target=net_thread, daemon=True).start()
    if BROADCAST:
        threading.Thread(target=broadcast_thread, daemon=True).start()
    print(f"tracker_solver web view on http://0.0.0.0:{WEB_PORT}")
    if BROADCAST:
        print(f"  broadcasting pose to udp://{BROADCAST_HOST}:{BROADCAST_PORT}")
    ThreadingHTTPServer(("0.0.0.0", WEB_PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()

