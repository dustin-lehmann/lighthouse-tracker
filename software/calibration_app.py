#!/usr/bin/env python3
"""
calibration_app.py — Vive testbed calibration app (live viz + interactive calibration).

Shows every libsurvive device (position + orientation axes) in an interactive 3D
view plus X-Y / X-Z / Y-Z plane projections, switchable between:
  * RAW        — libsurvive's world frame, as reported (verify conventions)
  * CALIBRATED — your testbed frame, via a reference tracker's known mount pose

Calibrate interactively (pick reference, prefilled testbed pose, Apply), see a
chessboard floor with the testbed border, and Save the mount to config.json so
the survey/stream tools use it.

Once calibrated, hit Publish to BROADCAST the base-station survey over UDP/JSON
(schema "vive-lighthouse-survey/1") to the network. Each robot's ESP32 picks up
the same broadcast and relays base_A.in_world -> SetWorldA(0x21) and
base_B.in_A -> SetBaseB(0x20) to its STM32, which then reports the tracker pose
in this testbed frame. The base survey is a property of the room, not the robot,
so one broadcast configures every tracker.

Testbed size, grid and network are configured in viz_config.yaml.

No third-party web deps (stdlib http.server + SSE). Needs pysurvive (+ numpy via
core, + pyyaml for the config). Run in the vive venv (binds all interfaces):
    ~/.virtualenvs/vive/bin/python calibration_app.py
Then open  http://<host>:8555
"""
import json
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import core as sl

try:
    import pysurvive
except ImportError:
    raise SystemExit("pysurvive not installed in this interpreter")

try:
    import yaml
except ImportError:
    yaml = None

PORT = 8555
CONFIG_PATH = "config.json"
VIZ_CFG_PATH = "viz_config.yaml"

_latest = {}
_lock = threading.Lock()

# Network publisher state (the tool's end purpose: ship the survey to the robots).
# Filled in by main() from viz_config.yaml + config.json; toggled via POST /publish.
_pub = {
    "active": False,     # broadcasting right now?
    "frame": None,       # T_testbed_world (4x4 list) pushed by the browser on calibrate
    "host": "255.255.255.255",
    "port": 8051,
    "rate": 4.0,         # Hz; bases are static, a few Hz just keeps late joiners fed
    "base_a": "LH0",     # which libsurvive lighthouse is firmware base A / base B
    "base_b": "LH1",
    "axis_fix": [1.0, 0.0, 0.0, 0.0],  # base-frame convention fix (see note below)
    "count": 0,          # datagrams sent
    "err": None,         # last send/visibility error, or None
    "last": None,        # last payload's A.in_world / B.in_A (for the UI)
}
_pub_lock = threading.Lock()


def _name(o):
    n = o.Name()
    return n.decode() if isinstance(n, bytes) else n


def _libsurvive_args():
    """argv for SimpleContext: base + config's libsurvive_args + --force-calibrate
    when this process was (re-)launched to solve the lighthouse poses fresh
    instead of trusting libsurvive's cached calibration (see /recalibrate)."""
    args = ["pysurvive"]
    try:
        with open(CONFIG_PATH) as f:
            args += [str(a) for a in json.load(f).get("libsurvive_args", [])]
    except (FileNotFoundError, ValueError):
        pass
    if "--force-calibrate" in sys.argv and "--force-calibrate" not in args:
        args.append("--force-calibrate")
    return args


def trigger_recalibrate():
    """Re-exec this process with --force-calibrate so the next SimpleContext
    ignores libsurvive's cached lighthouse poses and recalibrates from scratch.
    Returns immediately so the HTTP response can flush; the browser's SSE
    reconnects once the server is back (~10 s)."""
    threading.Thread(target=_reexec_forcing_calibration, daemon=True).start()
    return {"recalibrating": True}


def _reexec_forcing_calibration():
    time.sleep(0.3)                       # let the HTTP 200 flush to the client
    argv = [sys.executable, *sys.argv]
    if "--force-calibrate" not in argv:
        argv.append("--force-calibrate")
    os.execv(sys.executable, argv)        # replaces this process; threads/socket die


def tracker_thread():
    ctx = pysurvive.SimpleContext(_libsurvive_args())
    while ctx.Running():
        updated = ctx.NextUpdated()                 # trackers come through here
        batch = ([updated] if updated is not None else []) + list(ctx.Objects())
        for o in batch:                             # lighthouses via Objects()
            rotpos = o.Pose()[0]
            rot = [rotpos.Rot[0], rotpos.Rot[1], rotpos.Rot[2], rotpos.Rot[3]]
            if not any(rot):
                continue
            T = sl.quat_pos_to_T(rot, [rotpos.Pos[0], rotpos.Pos[1], rotpos.Pos[2]])
            R = T[:3, :3]
            with _lock:
                _latest[_name(o)] = {
                    "p": T[:3, 3].tolist(),
                    "ax": R[:, 0].tolist(),
                    "ay": R[:, 1].tolist(),
                    "az": R[:, 2].tolist(),
                    "q": rot,
                }


def load_viz_cfg():
    cfg = {"testbed": {"size": [3.0, 3.0], "origin": [0.0, 0.0]}, "grid": 0.5,
           "network": {"host": "255.255.255.255", "port": 8051}}
    if yaml:
        try:
            with open(VIZ_CFG_PATH) as f:
                user = yaml.safe_load(f) or {}
            for k, v in user.items():
                if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                    cfg[k].update(v)
                else:
                    cfg[k] = v
        except FileNotFoundError:
            pass
    return cfg


def page_cfg():
    """Config injected into the page: testbed/grid + any saved mount pose."""
    c = load_viz_cfg()
    try:
        with open(CONFIG_PATH) as f:
            j = json.load(f)
        m = j.get("tracker_mount_in_testbed")
        if m:
            c["mount"] = {"quat": m.get("quat_wxyz"), "pos": m.get("pos_xyz")}
    except (FileNotFoundError, ValueError):
        pass
    return c


def save_config(payload):
    try:
        with open(CONFIG_PATH) as f:
            cfg = json.load(f)
    except (FileNotFoundError, ValueError):
        cfg = {}
    cfg["tracker_name"] = payload.get("tracker_name", "")
    cfg["tracker_mount_in_testbed"] = {
        "quat_wxyz": [float(v) for v in payload["quat"]],
        "pos_xyz": [float(v) for v in payload["pos"]],
    }
    with open(CONFIG_PATH, "w") as f:
        json.dump(cfg, f, indent=2)
    return {"saved": os.path.abspath(CONFIG_PATH),
            "tracker_mount_in_testbed": cfg["tracker_mount_in_testbed"]}


def _kabsch(src, tgt):
    cs, ct = src.mean(0), tgt.mean(0)
    H = (src - cs).T @ (tgt - ct)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return R, ct - R @ cs


def compute_frame(payload):
    """Fit T_testbed_world from captured known points (positions only, averaged).

    payload = {captures:[{testbed:[x,y,z], devices:{name:{p,ax,ay,az}}}], corner:[x,y,z]}
    Returns the 4x4 testbed-from-world frame, residuals, and the equivalent mount
    pose of the fixed reference tracker (so it can be saved to config.json).
    """
    caps = payload.get("captures", [])
    corner = payload.get("corner")
    if len(caps) < 2:
        raise ValueError("capture at least 2 points (3+ recommended)")
    trk = set.intersection(*[
        {n for n in c["devices"] if not n.upper().startswith("LH")} for c in caps])
    if not trk:
        raise ValueError("no tracker present in all captures")
    var = {n: float(np.var([c["devices"][n]["p"] for c in caps], axis=0).sum()) for n in trk}
    roving, fixed = max(var, key=var.get), min(var, key=var.get)
    have_fixed = fixed != roving and corner is not None

    src = [c["devices"][roving]["p"] for c in caps]
    tgt = [list(c["testbed"]) for c in caps]
    if have_fixed:
        src.append(np.mean([c["devices"][fixed]["p"] for c in caps], axis=0).tolist())
        tgt.append([float(v) for v in corner])
    elif len(caps) < 3:
        raise ValueError("with only one tracker, capture 3+ points")
    src, tgt = np.array(src, float), np.array(tgt, float)

    R, t = _kabsch(src, tgt)
    frame = [[float(R[i, 0]), float(R[i, 1]), float(R[i, 2]), float(t[i])] for i in range(3)]
    frame.append([0.0, 0.0, 0.0, 1.0])
    resid = [round(float(np.linalg.norm(R @ s + t - g) * 1000), 1) for s, g in zip(src, tgt)]
    out = {"frame": frame, "fixed": fixed if have_fixed else roving, "roving": roving,
           "n_points": int(len(src)),
           "rms_mm": round(float(np.sqrt(np.mean(np.square((R @ src.T).T + t - tgt)))) * 1000, 1),
           "residuals_mm": resid,
           "bases_in_testbed": {n: [round(float((R @ np.array(d["p"]) + t)[i]), 3) for i in range(3)]
                                for n, d in caps[-1]["devices"].items() if n.upper().startswith("LH")}}
    if have_fixed:                       # equivalent single-tracker mount, for saving
        fc = caps[-1]["devices"][fixed]
        Tf = np.eye(4)
        Tf[:3, 0], Tf[:3, 1], Tf[:3, 2], Tf[:3, 3] = fc["ax"], fc["ay"], fc["az"], fc["p"]
        q, p = sl.T_to_quat_pos(np.array(frame) @ Tf)
        out["mount_quat"] = [round(float(v), 6) for v in q]
        out["mount_pos"] = [round(float(v), 4) for v in p]
    return out


# --------------------------------------------------------------------------- #
# network publishing (survey -> UDP/JSON broadcast -> ESP32 -> STM32)
# --------------------------------------------------------------------------- #
def _T_from_latest(name):
    """4x4 world pose of a streamed device, or None if not currently visible."""
    with _lock:
        d = _latest.get(name)
    if not d:
        return None
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = d["ax"], d["ay"], d["az"], d["p"]
    return T


def pub_summary():
    with _pub_lock:
        return {"active": _pub["active"], "count": _pub["count"], "err": _pub["err"],
                "host": _pub["host"], "port": _pub["port"], "last": _pub["last"]}


def set_publish(payload):
    """Start/stop the broadcaster. Body: {active: bool, frame?: 4x4 (T_testbed_world)}."""
    if payload.get("active"):
        _init_publisher()   # reload host/port/rate/base_axis_fix from viz_config on each (re)start
    with _pub_lock:
        if payload.get("frame"):
            _pub["frame"] = payload["frame"]
        _pub["active"] = bool(payload.get("active"))
        if not _pub["active"]:
            _pub["err"] = None
    return pub_summary()


def publisher_thread():
    """Broadcast the base-station survey in the testbed frame as JSON datagrams.

    Recomputes from the live lighthouse poses each tick using the frozen
    calibration frame, so a base that re-solves self-heals and a late-booting
    ESP32 always gets a fresh value. base_A.in_world -> SetWorldA(0x21),
    base_B.in_A -> SetBaseB(0x20) on the firmware side.

    NOTE (base-axis convention): libsurvive's lighthouse frame looks down -Z;
    the firmware models a base looking down +Z (tracker_pose.h). The configurable
    `axis_fix` quaternion is post-multiplied onto each base pose to bridge that.
    Default is identity — determine the real fix empirically at firmware bring-up
    (compare the tracker's reported world pose to a known spot, adjust, repeat).
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    while True:
        with _pub_lock:
            st = dict(_pub)
        if not st["active"] or st["frame"] is None:
            time.sleep(0.1)
            continue
        frame = np.array(st["frame"], float)
        Rfix = sl.quat_pos_to_T(st["axis_fix"], [0.0, 0.0, 0.0])
        T_W_A = _T_from_latest(st["base_a"])
        T_W_B = _T_from_latest(st["base_b"])
        err = None
        if T_W_A is None:
            err = f"base A ({st['base_a']}) not visible"
        else:
            T_W_A = T_W_A @ Rfix
            T_W_B = (T_W_B @ Rfix) if T_W_B is not None else None
            T_tb_A = frame @ T_W_A
            T_tb_B = (frame @ T_W_B) if T_W_B is not None else None
            T_A_B = (sl.invert_T(T_W_A) @ T_W_B) if T_W_B is not None else None
            payload = sl.build_payload(T_tb_A, T_tb_B, T_A_B, None,
                                       "testbed", st["base_a"], st["base_b"])
            try:
                sock.sendto(json.dumps(payload).encode(), (st["host"], st["port"]))
            except OSError as e:
                err = str(e)
            else:
                with _pub_lock:
                    _pub["count"] += 1
                    _pub["last"] = {"A": payload["base_A"]["in_world"],
                                    "B_in_A": payload["base_B"]["in_A"]}
        with _pub_lock:
            _pub["err"] = err
        time.sleep(1.0 / max(1.0, st["rate"]))


HTML = r"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>Vive testbed calibration</title>
<style>
  :root{color-scheme:dark}
  *{box-sizing:border-box}
  html,body{height:100%;margin:0}
  body{background:#0d1117;color:#c9d1d9;font-family:ui-monospace,Menlo,Consolas,monospace;
       display:flex;flex-direction:column;overflow:hidden;font-size:13px}
  header{height:48px;flex:0 0 auto;display:flex;align-items:center;gap:14px;padding:0 16px;
         background:#161b22;border-bottom:1px solid #30363d}
  header h1{font-size:14px;margin:0;font-weight:700;letter-spacing:.5px;white-space:nowrap}
  .badge{font-size:12px;padding:4px 11px;border-radius:20px;font-weight:700;white-space:nowrap}
  .badge.cal{background:#0f5132;color:#3fb950;border:1px solid #238636}
  .badge.nocal{background:#3d1f24;color:#f85149;border:1px solid #6e2530}
  .seg{display:flex;border:1px solid #30363d;border-radius:6px;overflow:hidden}
  .seg button{background:#161b22;color:#9da7b1;border:0;padding:6px 13px;font:inherit;font-size:12px;cursor:pointer}
  .seg button.on{background:#1f6feb;color:#fff}
  .seg button:disabled{opacity:.4;cursor:not-allowed}
  button.pub{font:inherit;font-size:12px;font-weight:700;padding:6px 13px;border-radius:6px;
             background:#21262d;color:#9da7b1;border:1px solid #30363d;cursor:pointer;white-space:nowrap}
  button.pub:hover:not(:disabled){border-color:#5b6673}
  button.pub:disabled{opacity:.4;cursor:not-allowed}
  button.pub.on{background:#0f5132;color:#3fb950;border-color:#238636;
                animation:pulse 1.6s ease-in-out infinite}
  @keyframes pulse{0%,100%{opacity:1}50%{opacity:.55}}
  #pubStat{font-size:11px;color:#8b949e;white-space:nowrap}
  .spacer{flex:1}
  #conn{font-size:12px;color:#8b949e;white-space:nowrap}
  main{flex:1;display:flex;min-height:0}
  aside{width:312px;flex:0 0 auto;background:#0f141a;border-right:1px solid #30363d;
        overflow-y:auto;padding:14px}
  aside h2{font-size:11px;text-transform:uppercase;letter-spacing:.6px;color:#7d8794;
           margin:18px 0 8px;border-bottom:1px solid #21262d;padding-bottom:4px}
  aside h2:first-child{margin-top:0}
  .field{display:flex;align-items:center;gap:6px;margin:7px 0;flex-wrap:wrap}
  .field>label{color:#9da7b1;min-width:62px}
  input.num{width:60px}
  input.num,select,aside button,#conn select{background:#0d1117;color:#c9d1d9;
       border:1px solid #30363d;border-radius:5px;padding:4px 6px;font:inherit;font-size:12px}
  aside button{cursor:pointer}
  aside button:hover{border-color:#5b6673}
  aside button.primary{background:#238636;border-color:#2ea043;color:#fff}
  aside button.accent{background:#1f6feb;border-color:#388bfd;color:#fff}
  input[type=range]{width:128px}
  .chk{display:flex;gap:14px;color:#9da7b1}
  .chk label{display:flex;gap:5px;align-items:center}
  #calStatus{white-space:pre-wrap;color:#3fb950;font-size:11px;margin-top:8px;line-height:1.45}
  #lhPoses{white-space:pre-wrap;color:#9da7b1;font-size:11px;margin-top:4px;line-height:1.5}
  #vecList{font-size:11px;margin-top:6px}
  #vecList .vrow{display:flex;align-items:center;gap:6px;padding:3px 0;border-bottom:1px solid #161d26}
  #vecList .vrow span{flex:1;color:#e879f9}
  #vecList .vdel{background:#3d1f24;border:1px solid #6e2530;color:#f85149;border-radius:4px;
                 padding:1px 7px;cursor:pointer;font:inherit;font-size:11px}
  table{border-collapse:collapse;font-size:11px;width:100%;margin-top:4px}
  td,th{border:1px solid #21262d;padding:2px 5px;text-align:right}
  th{background:#161b22;color:#7d8794;text-align:center}
  td.dev{text-align:left;font-weight:700;color:#fff}
  .stage{flex:1;display:flex;flex-direction:column;min-width:0}
  .stage3d{flex:1;position:relative;min-height:0}
  .planes{height:208px;flex:0 0 auto;display:flex;border-top:1px solid #30363d}
  .cell{flex:1;position:relative;border-right:1px solid #21262d}
  .cell:last-child{border-right:0}
  canvas{position:absolute;inset:0;width:100%;height:100%;display:block}
  .hint{position:absolute;left:10px;bottom:8px;font-size:11px;color:#56606b;pointer-events:none}
</style></head>
<body>
<header>
  <h1>VIVE TESTBED CALIBRATION</h1>
  <span id="calBadge" class="badge nocal">○ NOT CALIBRATED</span>
  <div class="seg">
    <button id="rawBtn" class="on">Raw world</button>
    <button id="calBtn" disabled>Testbed</button>
  </div>
  <button id="pubBtn" class="pub" disabled title="Broadcast the base-station survey to the network (calibrate first)">▷ Publish</button>
  <span id="pubStat"></span>
  <span class="spacer"></span>
  <span id="conn">connecting…</span>
</header>
<main>
  <aside>
    <h2>Calibration</h2>
    <div class="field"><label>reference</label>
      <select id="refSel"></select><button id="autoBtn">auto</button></div>
    <div class="field"><label>pos&nbsp;m</label>
      <input class="num" id="cpx"><input class="num" id="cpy"><input class="num" id="cpz"></div>
    <div class="field"><label>quat&nbsp;wxyz</label>
      <input class="num" id="cqw"><input class="num" id="cqx">
      <input class="num" id="cqy"><input class="num" id="cqz"></div>
    <div class="field">
      <button id="applyBtn" class="accent">Apply</button>
      <button id="saveBtn" class="primary">Save to config</button></div>
    <div class="field">
      <button id="recalBtn" title="Re-solve the lighthouse poses from scratch (ignores libsurvive's cached calibration). Do this after moving a base station. Restarts the tracker (~10 s), then re-applies this calibration.">↻ Force libsurvive recalibrate</button></div>
    <div id="calStatus"></div>

    <h2>Multi-point fit (skew-free)</h2>
    <div class="field"><label>point&nbsp;m</label>
      <input class="num" id="mpx"><input class="num" id="mpy"><input class="num" id="mpz"></div>
    <div class="field"><button id="capBtn">Capture point</button>
      <button id="mpClr">Clear</button><span id="capN" style="color:#7d8794">0 pts</span></div>
    <div class="field"><button id="compBtn" class="accent">Compute &amp; apply fit</button></div>

    <h2>2-marker yaw fix (interim)</h2>
    <div class="field"><label>2nd marker</label><select id="m2Sel"></select></div>
    <div class="field"><label>its x y</label>
      <input class="num" id="m2x"><input class="num" id="m2y"></div>
    <div class="field"><button id="m2Btn" class="accent">Apply 2-marker fix</button></div>

    <h2>Frame vectors</h2>
    <div class="field"><label>frame</label><select id="vecFrame"></select></div>
    <div class="field"><label>vec&nbsp;xyz</label>
      <input class="num" id="vvx"><input class="num" id="vvy"><input class="num" id="vvz"></div>
    <div class="field"><button id="vecAdd" class="accent">Add vector</button>
      <button id="vecClr">Clear</button></div>
    <div id="vecList"></div>

    <h2>View</h2>
    <div class="field"><label>axis len</label>
      <input id="axlen" type="range" min="0.1" max="1.5" step="0.05" value="0.5">
      <span id="axlenv">0.5 m</span></div>
    <div class="field"><label>zoom</label>
      <input id="zoom" type="range" min="0.2" max="4" step="0.05" value="1">
      <span id="zoomv">1.0×</span></div>
    <div class="field chk">
      <label><input id="autofit" type="checkbox" checked> autofit</label>
      <label><input id="trail" type="checkbox"> trail</label>
      <label><input id="pause" type="checkbox"> pause</label></div>

    <h2>Devices</h2>
    <table id="tbl"><thead><tr><th>device</th><th>x</th><th>y</th><th>z</th></tr></thead>
      <tbody></tbody></table>

    <h2>Lighthouse poses (testbed)</h2>
    <div id="lhPoses"></div>
  </aside>
  <div class="stage">
    <div class="stage3d"><canvas id="c3D"></canvas>
      <div class="hint">drag to orbit · scroll to zoom</div></div>
    <div class="planes">
      <div class="cell"><canvas id="cXY"></canvas></div>
      <div class="cell"><canvas id="cXZ"></canvas></div>
      <div class="cell"><canvas id="cYZ"></canvas></div>
    </div>
  </div>
</main>

<script>
const CFG = __VIZCFG__;
const PLANES=[{id:"cXY",h:0,v:1,title:"X–Y top",hl:"X",vl:"Y"},
              {id:"cXZ",h:0,v:2,title:"X–Z front",hl:"X",vl:"Z"},
              {id:"cYZ",h:1,v:2,title:"Y–Z side",hl:"Y",vl:"Z"}];
const AXC=["#ff6b6b","#69db7c","#4dabf7"], DOTC=["#ffd43b","#da77f2","#ffa94d","#63e6be"];
const BORDER="#2f81f7";
let devices={},trails={},view3d={yaw:-0.7,pitch:0.6},viewMode="raw",cal=null,collecting=null,booted=false,recalPending=false,publishing=false;
let gShown={},gT=ident4();
let frameVecs=[],vecId=0;     // user-drawn vectors in a lighthouse frame
const $=id=>document.getElementById(id);

function ident4(){return [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];}
function quatToR(q){let[w,x,y,z]=q;const n=Math.hypot(w,x,y,z)||1;w/=n;x/=n;y/=n;z/=n;
  return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
          [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];}
function mat4(R,t){return [[R[0][0],R[0][1],R[0][2],t[0]],[R[1][0],R[1][1],R[1][2],t[1]],
                           [R[2][0],R[2][1],R[2][2],t[2]],[0,0,0,1]];}
function matToQuat(R){const m00=R[0][0],m01=R[0][1],m02=R[0][2],m10=R[1][0],m11=R[1][1],m12=R[1][2],
  m20=R[2][0],m21=R[2][1],m22=R[2][2],tr=m00+m11+m22;let w,x,y,z,s;
  if(tr>0){s=Math.sqrt(tr+1)*2;w=0.25*s;x=(m21-m12)/s;y=(m02-m20)/s;z=(m10-m01)/s;}
  else if(m00>m11&&m00>m22){s=Math.sqrt(1+m00-m11-m22)*2;w=(m21-m12)/s;x=0.25*s;y=(m01+m10)/s;z=(m02+m20)/s;}
  else if(m11>m22){s=Math.sqrt(1+m11-m00-m22)*2;w=(m02-m20)/s;x=(m01+m10)/s;y=0.25*s;z=(m12+m21)/s;}
  else{s=Math.sqrt(1+m22-m00-m11)*2;w=(m10-m01)/s;x=(m02+m20)/s;y=(m12+m21)/s;z=0.25*s;}
  const n=Math.hypot(w,x,y,z)||1;return [w/n,x/n,y/n,z/n];}
function devT(d){return [[d.ax[0],d.ay[0],d.az[0],d.p[0]],[d.ax[1],d.ay[1],d.az[1],d.p[1]],
                         [d.ax[2],d.ay[2],d.az[2],d.p[2]],[0,0,0,1]];}
function mul4(A,B){const C=ident4();for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;
  for(let k=0;k<4;k++)s+=A[i][k]*B[k][j];C[i][j]=s;}return C;}
function invRigid(T){const R=[[T[0][0],T[1][0],T[2][0]],[T[0][1],T[1][1],T[2][1]],[T[0][2],T[1][2],T[2][2]]],
  t=[T[0][3],T[1][3],T[2][3]];
  return mat4(R,[-(R[0][0]*t[0]+R[0][1]*t[1]+R[0][2]*t[2]),-(R[1][0]*t[0]+R[1][1]*t[1]+R[1][2]*t[2]),
                 -(R[2][0]*t[0]+R[2][1]*t[1]+R[2][2]*t[2])]);}
function ap4(T,p){return [T[0][0]*p[0]+T[0][1]*p[1]+T[0][2]*p[2]+T[0][3],
  T[1][0]*p[0]+T[1][1]*p[1]+T[1][2]*p[2]+T[1][3],T[2][0]*p[0]+T[2][1]*p[1]+T[2][2]*p[2]+T[2][3]];}
function apR(T,v){return [T[0][0]*v[0]+T[0][1]*v[1]+T[0][2]*v[2],T[1][0]*v[0]+T[1][1]*v[1]+T[1][2]*v[2],
  T[2][0]*v[0]+T[2][1]*v[1]+T[2][2]*v[2]];}
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const norm=a=>{const n=Math.hypot(a[0],a[1],a[2])||1;return [a[0]/n,a[1]/n,a[2]/n];};

const trkNames=()=>Object.keys(devices).filter(n=>!n.toUpperCase().startsWith("LH"));
const lhNames =()=>Object.keys(devices).filter(n=> n.toUpperCase().startsWith("LH"));
const readPos =()=>[+$("cpx").value,+$("cpy").value,+$("cpz").value];
const readQuat=()=>[+$("cqw").value,+$("cqx").value,+$("cqy").value,+$("cqz").value];
const curMount=()=>mat4(quatToR(readQuat()),readPos());
function frameFor(ref,mount){return devices[ref]?mul4(mount,invRigid(devT(devices[ref]))):null;}
function autoRef(){ // reference = the one whose mount lands the bases nearest the testbed
  const mount=curMount(),lhs=lhNames(),o=CFG.testbed.origin,s=CFG.testbed.size;
  const x0=o[0],y0=o[1],x1=o[0]+s[0],y1=o[1]+s[1];
  let best=null,bestScore=1e18;
  for(const t of trkNames()){const T=frameFor(t,mount);if(!T||!lhs.length)continue;
    let score=0;
    for(const l of lhs){const b=ap4(T,devices[l].p);
      const dx=Math.max(x0-b[0],0,b[0]-x1),dy=Math.max(y0-b[1],0,b[1]-y1);
      score+=Math.hypot(dx,dy)+Math.max(0,-b[2])*5;}     // outside-box dist + below-floor penalty
    if(score<bestScore){bestScore=score;best=t;}}
  return best;}

function bounds(){let lo=[1e9,1e9,1e9],hi=[-1e9,-1e9,-1e9],any=false;
  for(const n in gShown){const p=gShown[n].p;any=true;
    for(let i=0;i<3;i++){lo[i]=Math.min(lo[i],p[i]);hi[i]=Math.max(hi[i],p[i]);}}
  if(viewMode==="cal"){const o=CFG.testbed.origin,s=CFG.testbed.size;any=true;
    for(const c of [[o[0],o[1],0],[o[0]+s[0],o[1]+s[1],0]]){
      for(let i=0;i<3;i++){lo[i]=Math.min(lo[i],c[i]);hi[i]=Math.max(hi[i],c[i]);}}}
  if(!any){lo=[-2,-2,-2];hi=[2,2,2];}return {lo,hi};}

function camBasis(yaw,pitch){const f=[-Math.cos(pitch)*Math.cos(yaw),-Math.cos(pitch)*Math.sin(yaw),-Math.sin(pitch)];
  const r=norm(cross(f,[0,0,1]));return {right:r,up:cross(r,f),fwd:f};}

function poly(g,pts,fill,stroke,w){g.beginPath();g.moveTo(pts[0][0],pts[0][1]);
  for(let k=1;k<pts.length;k++)g.lineTo(pts[k][0],pts[k][1]);g.closePath();
  if(fill){g.fillStyle=fill;g.fill();}if(stroke){g.strokeStyle=stroke;g.lineWidth=w||1;g.stroke();}}

function draw3d(){const cv=$("c3D"),g=cv.getContext("2d"),W=cv.width,H=cv.height;
  g.fillStyle="#0a0e13";g.fillRect(0,0,W,H);
  const axlen=+$("axlen").value,zoom=+$("zoom").value,autofit=$("autofit").checked;
  const {lo,hi}=bounds();let c=[(lo[0]+hi[0])/2,(lo[1]+hi[1])/2,(lo[2]+hi[2])/2];
  let span=Math.max(hi[0]-lo[0],hi[1]-lo[1],hi[2]-lo[2],1)+2*axlen+1;
  if(!autofit){c=[0,0,0];span=10;}
  const scale=(Math.min(W,H)-60)/span*zoom,B=camBasis(view3d.yaw,view3d.pitch);
  const P2=p=>{const d=sub(p,c);return [W/2+dot(d,B.right)*scale,H/2-dot(d,B.up)*scale];};
  const ln=(A,Bp,col,w)=>{const a=P2(A),b=P2(Bp);g.strokeStyle=col;g.lineWidth=w||1;
    g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();};
  drawFloor3d(g,P2,ln,lo,hi);
  ln([0,0,0],[1,0,0],"#ff6b6b",3);ln([0,0,0],[0,1,0],"#69db7c",3);ln([0,0,0],[0,0,1],"#4dabf7",3);
  const lab=(p,t,col)=>{const q=P2(p);g.fillStyle=col;g.font="13px monospace";g.fillText(t,q[0]+3,q[1]);};
  lab([1.15,0,0],"X","#ff6b6b");lab([0,1.15,0],"Y","#69db7c");lab([0,0,1.15],"Z","#4dabf7");
  const names=Object.keys(gShown).sort((a,b)=>dot(sub(gShown[b].p,c),B.fwd)-dot(sub(gShown[a].p,c),B.fwd));
  let di=0;
  for(const n of names){const d=gShown[n],p=d.p;
    if($("trail").checked&&trails[n]&&trails[n].length>1){g.strokeStyle="#39414d";g.lineWidth=1;g.beginPath();
      trails[n].forEach((tp,i)=>{const q=P2(ap4(gT,tp));i?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1]);});g.stroke();}
    [d.ax,d.ay,d.az].forEach((e,a)=>{const ep=[p[0]+axlen*e[0],p[1]+axlen*e[1],p[2]+axlen*e[2]];
      ln(p,ep,AXC[a],2.5);const q=P2(ep);g.fillStyle=AXC[a];g.font="11px monospace";g.fillText("xyz"[a],q[0]+2,q[1]);});
    const q=P2(p);g.fillStyle=DOTC[di%DOTC.length];g.beginPath();g.arc(q[0],q[1],5,0,7);g.fill();
    g.fillStyle="#fff";g.font="13px monospace";g.fillText(n,q[0]+8,q[1]-8);di++;}
  for(const v of frameVecs){const d=gShown[v.frame];if(!d)continue;const tp=vecTipDisplay(v);
    ln(d.p,tp,"#e879f9",2.5);const q=P2(tp);g.fillStyle="#e879f9";g.beginPath();g.arc(q[0],q[1],4,0,7);g.fill();}
  g.fillStyle="#7d8794";g.font="12px monospace";
  g.fillText(viewMode==="cal"?"TESTBED frame":"RAW world frame",10,18);
}

function drawFloor3d(g,P2,ln,lo,hi){const gs=CFG.grid;
  if(viewMode==="cal"){const o=CFG.testbed.origin,s=CFG.testbed.size;
    const x0=o[0],y0=o[1],x1=o[0]+s[0],y1=o[1]+s[1];
    const nx=Math.max(1,Math.round(s[0]/gs)),ny=Math.max(1,Math.round(s[1]/gs));
    for(let i=0;i<nx;i++)for(let j=0;j<ny;j++){const ax=x0+i*gs,ay=y0+j*gs;
      poly(g,[[ax,ay,0],[ax+gs,ay,0],[ax+gs,ay+gs,0],[ax,ay+gs,0]].map(P2),((i+j)&1)?"#10171f":"#0b1117",null);}
    poly(g,[[x0,y0,0],[x1,y0,0],[x1,y1,0],[x0,y1,0]].map(P2),null,BORDER,2.5);
    const lp=P2([x1,y1,0]);g.fillStyle=BORDER;g.font="12px monospace";g.fillText(s[0]+"×"+s[1]+" m",lp[0]+5,lp[1]);
  }else{const x0=Math.floor(lo[0]/gs)*gs,x1=Math.ceil(hi[0]/gs)*gs,y0=Math.floor(lo[1]/gs)*gs,y1=Math.ceil(hi[1]/gs)*gs;
    for(let x=x0;x<=x1+1e-6;x+=gs)ln([x,y0,0],[x,y1,0],"#161d26",1);
    for(let y=y0;y<=y1+1e-6;y+=gs)ln([x0,y,0],[x1,y,0],"#161d26",1);}
}

function draw2d(){const axlen=+$("axlen").value,zoom=+$("zoom").value,autofit=$("autofit").checked;
  const {lo,hi}=bounds(),gs=CFG.grid,o=CFG.testbed.origin,s=CFG.testbed.size;
  for(const pl of PLANES){const cv=$(pl.id),g=cv.getContext("2d"),W=cv.width,H=cv.height;
    g.fillStyle="#0a0e13";g.fillRect(0,0,W,H);
    let ch=(lo[pl.h]+hi[pl.h])/2,cv2=(lo[pl.v]+hi[pl.v])/2;
    let span=Math.max(hi[pl.h]-lo[pl.h],hi[pl.v]-lo[pl.v],1)+2*axlen+1;
    if(!autofit){ch=0;cv2=0;span=10;}
    const sc=(Math.min(W,H)-30)/span*zoom,PX=w=>W/2+(w-ch)*sc,PY=w=>H/2-(w-cv2)*sc;
    // faint grid
    g.strokeStyle="#141b23";g.lineWidth=1;
    for(let m=Math.ceil((ch-span/2)/gs)*gs;m<=ch+span/2;m+=gs){const x=PX(m);g.beginPath();g.moveTo(x,0);g.lineTo(x,H);g.stroke();}
    for(let m=Math.ceil((cv2-span/2)/gs)*gs;m<=cv2+span/2;m+=gs){const y=PY(m);g.beginPath();g.moveTo(0,y);g.lineTo(W,y);g.stroke();}
    // testbed overlay (calibrated only)
    if(viewMode==="cal"){const x0=o[0],y0=o[1],x1=o[0]+s[0],y1=o[1]+s[1];
      if(pl.id==="cXY"){const nx=Math.round(s[0]/gs),ny=Math.round(s[1]/gs);
        for(let i=0;i<nx;i++)for(let j=0;j<ny;j++){if(!((i+j)&1))continue;
          const X=PX(x0+i*gs),Y=PY(y0+(j+1)*gs);g.fillStyle="#10171f";
          g.fillRect(X,Y,PX(x0+(i+1)*gs)-X,PY(y0+j*gs)-Y);}
        g.strokeStyle=BORDER;g.lineWidth=2;g.strokeRect(PX(x0),PY(y1),PX(x1)-PX(x0),PY(y0)-PY(y1));
      }else{const a=pl.h===0?x0:y0,b=pl.h===0?x1:y1;   // ground line at z=0
        g.strokeStyle=BORDER;g.lineWidth=2;g.beginPath();g.moveTo(PX(a),PY(0));g.lineTo(PX(b),PY(0));g.stroke();}
    }
    // origin axes
    g.strokeStyle="#3a4654";g.lineWidth=1.5;
    g.beginPath();g.moveTo(PX(0),0);g.lineTo(PX(0),H);g.stroke();
    g.beginPath();g.moveTo(0,PY(0));g.lineTo(W,PY(0));g.stroke();
    g.fillStyle="#7d8794";g.font="12px monospace";g.fillText(pl.title,8,16);
    g.fillStyle="#566";g.font="11px monospace";g.fillText(pl.hl,W-12,PY(0)-4);g.fillText(pl.vl,PX(0)+4,12);
    let di=0;
    for(const n in gShown){const d=gShown[n],p=d.p,x=PX(p[pl.h]),y=PY(p[pl.v]);
      if($("trail").checked&&trails[n]){g.strokeStyle="#39414d";g.lineWidth=1;g.beginPath();
        trails[n].forEach((tp,i)=>{const q=ap4(gT,tp);const tx=PX(q[pl.h]),ty=PY(q[pl.v]);i?g.lineTo(tx,ty):g.moveTo(tx,ty);});g.stroke();}
      [d.ax,d.ay,d.az].forEach((e,a)=>{g.strokeStyle=AXC[a];g.lineWidth=2.2;g.beginPath();g.moveTo(x,y);
        g.lineTo(PX(p[pl.h]+axlen*e[pl.h]),PY(p[pl.v]+axlen*e[pl.v]));g.stroke();});
      g.fillStyle=DOTC[di%DOTC.length];g.beginPath();g.arc(x,y,3.5,0,7);g.fill();
      g.fillStyle="#fff";g.font="11px monospace";g.fillText(n,x+6,y-6);di++;}
    for(const v of frameVecs){const d=gShown[v.frame];if(!d)continue;const tp=vecTipDisplay(v);
      g.strokeStyle="#e879f9";g.lineWidth=2;g.beginPath();
      g.moveTo(PX(d.p[pl.h]),PY(d.p[pl.v]));g.lineTo(PX(tp[pl.h]),PY(tp[pl.v]));g.stroke();}
  }
}

function computeShown(){gT=(viewMode==="cal"&&cal)?cal.frame:ident4();   // frozen frame, no live jitter
  gShown={};for(const n in devices){const d=devices[n];
    gShown[n]={p:ap4(gT,d.p),ax:apR(gT,d.ax),ay:apR(gT,d.ay),az:apR(gT,d.az),q:d.q};}}
function draw(){computeShown();draw3d();draw2d();
  const tb=$("tbl").querySelector("tbody");tb.innerHTML="";
  for(const n in gShown){const p=gShown[n].p,f=v=>v.toFixed(3);
    tb.innerHTML+=`<tr><td class="dev">${n}</td><td>${f(p[0])}</td><td>${f(p[1])}</td><td>${f(p[2])}</td></tr>`;}
  updateLhPoses();updateVecEnds();}
function updateLhPoses(){const el=$("lhPoses");
  if(!cal){el.textContent="calibrate to see lighthouse poses";return;}
  let s="";
  for(const lh of lhNames()){const d=devices[lh];if(!d)continue;
    const T=mul4(cal.frame,devT(d));                       // T_testbed_lighthouse
    const R=[[T[0][0],T[0][1],T[0][2]],[T[1][0],T[1][1],T[1][2]],[T[2][0],T[2][1],T[2][2]]];
    const q=matToQuat(R),p=[T[0][3],T[1][3],T[2][3]];
    s+=`${lh}\n  pos  [${p.map(v=>v.toFixed(3)).join(", ")}] m\n`+
       `  quat [${q.map(v=>v.toFixed(4)).join(", ")}]  wxyz, LH→testbed\n`;}
  el.textContent=s||"no lighthouses visible";}

// Endpoint of a frame vector in the CURRENT display frame (raw or testbed), for drawing.
function vecTipDisplay(v){const d=gShown[v.frame];if(!d)return null;const b=d.p;
  return [b[0]+v.v[0]*d.ax[0]+v.v[1]*d.ay[0]+v.v[2]*d.az[0],
          b[1]+v.v[0]*d.ax[1]+v.v[1]*d.ay[1]+v.v[2]*d.az[1],
          b[2]+v.v[0]*d.ax[2]+v.v[1]*d.ay[2]+v.v[2]*d.az[2]];}

function fit(){for(const id of ["c3D","cXY","cXZ","cYZ"]){const cv=$(id),w=cv.clientWidth|0,h=cv.clientHeight|0;
  if(w&&(cv.width!==w||cv.height!==h)){cv.width=w;cv.height=h;}}draw();}
window.addEventListener("resize",fit);

function setCalState(){const b=$("calBadge");
  if(cal){b.className="badge cal";b.textContent="● CALIBRATED · ref "+cal.ref;$("calBtn").disabled=false;}
  else{b.className="badge nocal";b.textContent="○ NOT CALIBRATED";$("calBtn").disabled=true;}
  $("pubBtn").disabled=!cal;
  if(!cal&&publishing)setPublish(false);}        // stop broadcasting if calibration is lost
function setMode(m){viewMode=m;$("rawBtn").classList.toggle("on",m==="raw");
  $("calBtn").classList.toggle("on",m==="cal");draw();}

// --- network publish (broadcast the survey to the robots' ESP32s) ---
async function setPublish(on){
  try{const body=on?{active:true,frame:cal.frame}:{active:false};
    await fetch("/publish",{method:"POST",headers:{"Content-Type":"application/json"},
      body:JSON.stringify(body)});}catch(e){}}
function pushFrame(){if(publishing&&cal)setPublish(true);}   // re-send after a re-calibrate
function updatePub(p){publishing=!!p.active;const b=$("pubBtn");
  b.classList.toggle("on",publishing);b.textContent=publishing?"■ Publishing":"▷ Publish";
  let s="";if(publishing){s=`→ ${p.host}:${p.port} · ${p.count} sent`;if(p.err)s+=" · ⚠ "+p.err;}
  else if(p.err)s="⚠ "+p.err;
  $("pubStat").textContent=s;$("pubStat").style.color=p.err?"#f85149":"#3fb950";}
$("pubBtn").onclick=()=>{if(cal)setPublish(!publishing);};

$("axlen").oninput=()=>{$("axlenv").textContent=$("axlen").value+" m";draw();};
$("zoom").oninput=()=>{$("zoomv").textContent=(+$("zoom").value).toFixed(1)+"×";draw();};
["autofit","trail","pause"].forEach(id=>$(id).onchange=draw);
$("rawBtn").onclick=()=>setMode("raw");
$("calBtn").onclick=()=>{if(cal)setMode("cal");};
$("autoBtn").onclick=()=>{const r=autoRef();if(r){$("refSel").value=r;$("calStatus").textContent="auto-detected reference: "+r;}
  else $("calStatus").textContent="auto-detect needs both lighthouses + a tracker";};
const dot4=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]+a[3]*b[3];
function avg3(ps){const a=[0,0,0];for(const p of ps)for(let i=0;i<3;i++)a[i]+=p[i];return a.map(v=>v/ps.length);}
function avgQuat(qs){const a=[0,0,0,0],q0=qs[0];for(const q of qs){const s=dot4(q,q0)<0?-1:1;
  for(let i=0;i<4;i++)a[i]+=s*q[i];}const n=Math.hypot(a[0],a[1],a[2],a[3])||1;return a.map(v=>v/n);}
function startApply(){const ref=$("refSel").value;
  if(!ref||!devices[ref]){$("calStatus").textContent="pick a present reference tracker";return;}
  collecting={ref,s:[],start:performance.now()};
  $("calStatus").textContent="waiting for libsurvive to converge…";}
function finalizeCal(win,notSettled){const ref=collecting.ref;
  const Tref=mat4(quatToR(avgQuat(win.map(x=>x.q))),avg3(win.map(x=>x.p)));
  cal={ref,frame:mul4(curMount(),invRigid(Tref))};   // frozen frame from converged, averaged reference
  collecting=null;setCalState();setMode("cal");showCalStatus(notSettled);pushFrame();}
function showCalStatus(notSettled){if(!cal)return;
  let s=(notSettled?"⚠ did not settle (8 s) — may be ~cm off\n":"")+"ref "+cal.ref+" → testbed (avg):\n";
  for(const l of lhNames()){const b=ap4(cal.frame,devices[l].p);
    s+=`  ${l}: [${b[0].toFixed(3)}, ${b[1].toFixed(3)}, ${b[2].toFixed(3)}]\n`;}
  for(const t of trkNames()){if(t===cal.ref||!devices[t])continue;const p=ap4(cal.frame,devices[t].p);
    s+=`  ${t}: [${p[0].toFixed(3)}, ${p[1].toFixed(3)}, ${p[2].toFixed(3)}]\n`;}
  $("calStatus").textContent=s;}
$("applyBtn").onclick=startApply;
$("recalBtn").onclick=async()=>{                       // force libsurvive to re-solve, then re-apply our calibration
  if(!confirm("Force a fresh libsurvive calibration?\n\nThe tracker restarts (~10 s) and the lighthouse poses are re-solved from scratch — do this after physically moving a base station. Your testbed calibration is then re-applied automatically."))return;
  recalPending=true;cal=null;collecting=null;booted=false;setCalState();setMode("raw");
  $("calStatus").textContent="forcing libsurvive recalibration — tracker restarting (~10 s)…";
  try{await fetch("/recalibrate",{method:"POST"});}catch(e){}   // the connection resets as the process re-execs; expected
};

// --- multi-point (skew-free) fit ---
let caps=[];
function capDevices(){const o={};for(const n in devices){const d=devices[n];
  o[n]={p:d.p.slice(),ax:d.ax.slice(),ay:d.ay.slice(),az:d.az.slice()};}return o;}
$("capBtn").onclick=()=>{const p=[+$("mpx").value,+$("mpy").value,+$("mpz").value];
  if(p.some(isNaN)){alert("enter point x y z");return;}
  if(!Object.keys(devices).length){alert("no devices streaming yet");return;}
  caps.push({testbed:p,devices:capDevices()});$("capN").textContent=caps.length+" pts";};
$("mpClr").onclick=()=>{caps=[];$("capN").textContent="0 pts";};
$("compBtn").onclick=async()=>{
  if(caps.length<2){$("calStatus").textContent="capture 2+ points (3+ recommended)";return;}
  try{const r=await fetch("/compute",{method:"POST",headers:{"Content-Type":"application/json"},
      body:JSON.stringify({captures:caps,corner:readPos()})});
    const j=await r.json();if(j.error){$("calStatus").textContent="error: "+j.error;return;}
    cal={ref:j.fixed,frame:j.frame};
    if(j.mount_quat)[$("cqw"),$("cqx"),$("cqy"),$("cqz")].forEach((el,i)=>el.value=j.mount_quat[i]);
    if(j.mount_pos)[$("cpx"),$("cpy"),$("cpz")].forEach((el,i)=>el.value=j.mount_pos[i]);
    setCalState();setMode("cal");pushFrame();
    let s=`multi-point fit · ${j.n_points} pts · RMS ${j.rms_mm} mm\nresiduals: ${j.residuals_mm.join(", ")} mm\n`;
    for(const b in j.bases_in_testbed)s+=`  ${b}: [${j.bases_in_testbed[b].join(", ")}]\n`;
    $("calStatus").textContent=s;
  }catch(e){$("calStatus").textContent="compute failed: "+e;}};

// --- 2-marker yaw fix (interim, two static markers) ---
function syncM2(){const sel=$("m2Sel");if(document.activeElement===sel)return;
  const trks=trkNames().sort(),have=[...sel.options].map(o=>o.value);
  if(have.join("|")===trks.join("|"))return;const cur=sel.value;
  sel.innerHTML=trks.map(n=>`<option>${n}</option>`).join("");
  sel.value=trks.includes(cur)?cur:(trks.find(n=>!cal||n!==cal.ref)||trks[0]||"");}
$("m2Btn").onclick=()=>{
  if(!cal||!devices[cal.ref]){$("calStatus").textContent="apply a single-marker calibration first (auto / Apply)";return;}
  const m2=$("m2Sel").value;
  if(!m2||!devices[m2]){$("calStatus").textContent="pick the 2nd marker";return;}
  if($("m2x").value===""||$("m2y").value===""){$("calStatus").textContent="enter the 2nd marker's x y";return;}
  const bx=+$("m2x").value,by=+$("m2y").value;
  const T0=cal.frame,a=ap4(T0,devices[cal.ref].p),b0=ap4(T0,devices[m2].p);
  const v0=[b0[0]-a[0],b0[1]-a[1]],v=[bx-a[0],by-a[1]],base=Math.hypot(v[0],v[1]);
  if(base<0.8){$("calStatus").textContent=`2nd marker only ${(base*1000).toFixed(0)} mm from reference — too close. Move it ≥1.5 m away (opposite side), then retry.`;return;}
  const th=Math.atan2(v[1],v[0])-Math.atan2(v0[1],v0[0]),c=Math.cos(th),s=Math.sin(th);
  const Rz=mat4([[c,-s,0],[s,c,0],[0,0,1]],[0,0,0]);
  const Tm=mat4([[1,0,0],[0,1,0],[0,0,1]],[-a[0],-a[1],-a[2]]);
  const Tp=mat4([[1,0,0],[0,1,0],[0,0,1]],[a[0],a[1],a[2]]);
  cal={ref:cal.ref,frame:mul4(Tp,mul4(Rz,mul4(Tm,T0)))};setMode("cal");pushFrame();
  const chk=ap4(cal.frame,devices[m2].p);
  $("calStatus").textContent=`2-marker yaw fix: rotated ${(th*180/Math.PI).toFixed(2)}° (baseline ${base.toFixed(2)} m)\n  ${m2}: [${chk[0].toFixed(3)}, ${chk[1].toFixed(3)}]  target [${bx}, ${by}]\n  tilt still from reference (one DOF) — add 3rd marker for skew-free.`;};
$("saveBtn").onclick=async()=>{try{const r=await fetch("/save",{method:"POST",
    headers:{"Content-Type":"application/json"},body:JSON.stringify({tracker_name:"",quat:readQuat(),pos:readPos()})});
  const j=await r.json();$("calStatus").textContent="saved to config.json:\n"+JSON.stringify(j.tracker_mount_in_testbed);
  }catch(e){$("calStatus").textContent="save failed: "+e;}};

// --- frame vectors: draw a vector defined in a lighthouse frame ---
function syncVecFrame(){const sel=$("vecFrame");if(document.activeElement===sel)return;
  const lhs=lhNames().sort(),have=[...sel.options].map(o=>o.value);
  if(have.join("|")===lhs.join("|"))return;const cur=sel.value;
  sel.innerHTML=lhs.map(n=>`<option>${n}</option>`).join("");sel.value=lhs.includes(cur)?cur:(lhs[0]||"");}
function vecEnd(v){const d=devices[v.frame];if(!d||!cal)return null;   // endpoint in testbed (global) frame
  return ap4(mul4(cal.frame,devT(d)),v.v);}
function renderVecList(){$("vecList").innerHTML=frameVecs.map(v=>
  `<div class="vrow"><span>${v.frame} [${v.v.join(", ")}] &rarr; <b id="vend${v.id}">…</b></span>`+
  `<button class="vdel" onclick="delVec(${v.id})">✕</button></div>`).join("");}
function delVec(id){frameVecs=frameVecs.filter(v=>v.id!==id);renderVecList();draw();}
function updateVecEnds(){for(const v of frameVecs){const el=$("vend"+v.id);if(!el)continue;
  const e=vecEnd(v);el.textContent=e?`[${e.map(c=>c.toFixed(3)).join(", ")}]`:"(needs calib + visible)";}}
$("vecAdd").onclick=()=>{const f=$("vecFrame").value;
  const v=[+$("vvx").value,+$("vvy").value,+$("vvz").value];
  if(!f){alert("no lighthouse frame available");return;}
  if(v.some(isNaN)){alert("enter vector x y z");return;}
  frameVecs.push({id:vecId++,frame:f,v});renderVecList();draw();};
$("vecClr").onclick=()=>{frameVecs=[];renderVecList();draw();};

function syncRefOptions(){const sel=$("refSel");if(document.activeElement===sel)return;
  const trks=trkNames().sort(),have=[...sel.options].map(o=>o.value);
  if(have.join("|")===trks.join("|"))return;const cur=sel.value;
  sel.innerHTML=trks.map(n=>`<option>${n}</option>`).join("");sel.value=trks.includes(cur)?cur:(trks[0]||"");}

// prefill from saved mount + 3D orbit
const m=CFG.mount;
if(m&&m.pos&&m.quat){[$("cpx"),$("cpy"),$("cpz")].forEach((el,i)=>el.value=m.pos[i]);
  [$("cqw"),$("cqx"),$("cqy"),$("cqz")].forEach((el,i)=>el.value=m.quat[i]);}
else{["cpx","cpy","cpz"].forEach((id,i)=>$(id).value=[0,0,0][i]);
  ["cqw","cqx","cqy","cqz"].forEach((id,i)=>$(id).value=[1,0,0,0][i]);}
$("mpx").value="0";$("mpy").value="0";$("mpz").value=$("cpz").value;  // points default to reference height
$("vvx").value="0";$("vvy").value="0";$("vvz").value="1";             // default frame vector = local +Z (1 m)
const c3=$("c3D");let drag=false,lx=0,ly=0;
c3.addEventListener("mousedown",e=>{drag=true;lx=e.clientX;ly=e.clientY;});
window.addEventListener("mouseup",()=>drag=false);
window.addEventListener("mousemove",e=>{if(!drag)return;
  view3d.yaw-=(e.clientX-lx)*0.01;view3d.pitch=Math.max(-1.5,Math.min(1.5,view3d.pitch+(e.clientY-ly)*0.01));
  lx=e.clientX;ly=e.clientY;draw();});
c3.addEventListener("wheel",e=>{e.preventDefault();let z=+$("zoom").value*(e.deltaY<0?1.1:0.9);
  z=Math.max(0.2,Math.min(4,z));$("zoom").value=z;$("zoomv").textContent=z.toFixed(1)+"×";draw();},{passive:false});

const es=new EventSource("/stream");
es.onopen=()=>$("conn").textContent=recalPending?"● reconnected · recalibrating…":"● connected";
es.onerror=()=>$("conn").textContent=recalPending?"↻ recalibrating — tracker restarting…":"✕ disconnected";
es.onmessage=ev=>{const msg=JSON.parse(ev.data);
  if(msg.publish)updatePub(msg.publish);                 // server is the source of truth for publish state
  if($("pause").checked)return;
  devices=msg.devices;
  for(const n in devices){(trails[n]=trails[n]||[]).push(devices[n].p.slice());if(trails[n].length>200)trails[n].shift();}
  syncRefOptions();syncM2();syncVecFrame();
  $("conn").textContent="● connected · "+Object.keys(devices).length+" dev";
  if(collecting&&devices[collecting.ref]){               // wait for convergence, then average the stable window
    const now=performance.now();
    collecting.s.push({p:devices[collecting.ref].p.slice(),q:devices[collecting.ref].q.slice(),t:now});
    while(collecting.s.length>600)collecting.s.shift();
    const el=now-collecting.start, win=collecting.s.filter(x=>x.t>=now-1000);
    if(win.length>=8){let lo=[1e9,1e9,1e9],hi=[-1e9,-1e9,-1e9];
      for(const x of win)for(let i=0;i<3;i++){lo[i]=Math.min(lo[i],x.p[i]);hi[i]=Math.max(hi[i],x.p[i]);}
      const spread=Math.max(hi[0]-lo[0],hi[1]-lo[1],hi[2]-lo[2]);
      $("calStatus").textContent=`converging… ${(el/1000).toFixed(1)}s · spread ${(spread*1000).toFixed(1)} mm`;
      if((el>=2000&&spread<0.002)||el>=8000)finalizeCal(win,el>=8000&&spread>=0.002);}}
  if(!booted&&m&&m.pos&&m.quat&&!collecting){const r=autoRef();   // auto-apply saved calibration once (also after a forced recal)
    if(r){$("refSel").value=r;booted=true;recalPending=false;startApply();}
    else if(recalPending)$("calStatus").textContent="recalibrating — waiting for the lighthouses to solve…";}
  draw();};
setCalState();fit();
</script>
</body></html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = HTML.replace("__VIZCFG__", json.dumps(page_cfg())).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            try:
                while True:
                    with _lock:
                        devices = dict(_latest)
                    data = json.dumps({"devices": devices, "publish": pub_summary()})
                    self.wfile.write(("data: " + data + "\n\n").encode())
                    self.wfile.flush()
                    time.sleep(0.05)
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length)
        try:
            if self.path == "/recalibrate":            # no body needed
                result = trigger_recalibrate()
            elif self.path == "/save":
                result = save_config(json.loads(raw))
            elif self.path == "/compute":
                result = compute_frame(json.loads(raw))
            elif self.path == "/publish":
                result = set_publish(json.loads(raw) if raw else {})
            else:
                self.send_response(404)
                self.end_headers()
                return
            code = 200
        except Exception as e:
            result = {"error": str(e)}
            code = 400
        out = json.dumps(result).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(out)))
        self.end_headers()
        self.wfile.write(out)




def _init_publisher():
    """Seed the publisher's network target + base mapping from the config files."""
    net = load_viz_cfg().get("network", {})
    with _pub_lock:
        _pub["host"] = net.get("host", _pub["host"])
        _pub["port"] = int(net.get("port", _pub["port"]))
        _pub["rate"] = float(net.get("rate_hz", _pub["rate"]))
        fix = net.get("base_axis_fix_quat")
        if fix and len(fix) == 4:
            _pub["axis_fix"] = [float(v) for v in fix]
    try:
        with open(CONFIG_PATH) as f:
            cfg = json.load(f)
        with _pub_lock:
            _pub["base_a"] = cfg.get("base_A_name", _pub["base_a"])
            _pub["base_b"] = cfg.get("base_B_name", _pub["base_b"])
    except (FileNotFoundError, ValueError):
        pass


def main():
    with open("/tmp/calibration_app.pid", "w") as f:
        f.write(str(os.getpid()))
    _init_publisher()
    threading.Thread(target=tracker_thread, daemon=True).start()
    threading.Thread(target=publisher_thread, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"calibration_app serving on http://0.0.0.0:{PORT}")
    with _pub_lock:
        print(f"  publisher target: udp://{_pub['host']}:{_pub['port']} "
              f"@ {_pub['rate']:g} Hz (base A={_pub['base_a']}, B={_pub['base_b']})")
    if "--force-calibrate" in sys.argv:
        print("  forcing a fresh libsurvive calibration this run")
    srv.serve_forever()


if __name__ == "__main__":
    main()
