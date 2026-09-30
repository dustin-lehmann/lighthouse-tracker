#!/usr/bin/env python3
"""ESP-only relative Lighthouse bearing viewer.

Listens for vive-tracker-angles/1 and vive-tracker-basecal/1 UDP messages from
the DIY tracker's ESP32. No Vive Tracker, libsurvive, or room survey is needed.
Run from software/: ../.venv/bin/python relative_tracker_app.py
Then open http://localhost:8557.

This shows relative angular motion. Metric XYZ needs the base-station poses.
"""
import argparse
import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import urlopen

UDP_PORT, WEB_PORT = 8052, 8557
ESP_TARGET = "255.255.255.255"
_lock = threading.Lock()
_state = {"angles": None, "angle_time": 0.0, "udp_time": 0.0,
          "source": None, "transport": None, "cal": {}}


def udp_thread():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", UDP_PORT))
    print(f"listening for ESP32 data on udp/{UDP_PORT}")
    while True:
        try:
            raw, addr = sock.recvfrom(8192)
            msg = json.loads(raw.decode())
        except (OSError, UnicodeDecodeError, ValueError):
            continue
        schema = msg.get("schema")
        with _lock:
            if schema == "vive-tracker-angles/1":
                now = time.monotonic()
                _state["angles"], _state["angle_time"], _state["udp_time"] = msg, now, now
                _state["source"], _state["transport"] = addr[0], "UDP 8052"
            elif schema == "vive-tracker-basecal/1" and msg.get("role") in ("A", "B"):
                _state["cal"][msg["role"]] = {**msg, "received": time.monotonic()}


def announce_thread():
    """Tell the ESP which PC should receive its UDP/8052 angle stream.

    The ESP records the sender of every UDP/8051 datagram before checking the
    schema, so this listener announcement does not alter its saved survey.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    payload = json.dumps({"schema": "vive-tracker-listener/1", "angles_port": UDP_PORT}).encode()
    while True:
        try:
            sock.sendto(payload, (ESP_TARGET, 8051))
        except OSError:
            pass
        time.sleep(1.0)


def http_thread():
    """Fallback to the ESP dashboard when the UDP stream is absent.

    New ESP firmware exposes all five diode angle arrays. Older firmware only
    exposes S0; retain that format as a compatibility fallback.
    """
    url = f"http://{ESP_TARGET}/data"
    while True:
        try:
            with urlopen(url, timeout=0.5) as response:
                data = json.load(response)
            a = data.get("angles", {})
            if a.get("have") and len(a.get("A", [])) == 2 and len(a.get("B", [])) == 2:
                full = all(len(a.get(k, [])) == 5 for k in ("A0", "A1", "B0", "B1"))
                msg = {
                    "schema": "vive-tracker-angles/1", "t": int(time.monotonic() * 1000),
                    "serialA": a.get("serialA", "00000000"), "serialB": a.get("serialB", "00000000"),
                    "haveA": a.get("haveA", 0) if full else (1 if a.get("validA") else 0),
                    "haveB": a.get("haveB", 0) if full else (1 if a.get("validB") else 0),
                    "aA0": a["A0"] if full else [a["A"][0], 0, 0, 0, 0],
                    "aA1": a["A1"] if full else [a["A"][1], 0, 0, 0, 0],
                    "aB0": a["B0"] if full else [a["B"][0], 0, 0, 0, 0],
                    "aB1": a["B1"] if full else [a["B"][1], 0, 0, 0, 0],
                }
                now = time.monotonic()
                with _lock:
                    if now - _state["udp_time"] > 0.5:
                        _state["angles"], _state["angle_time"] = msg, now
                        _state["source"] = ESP_TARGET
                        _state["transport"] = "HTTP fallback" if full else "HTTP fallback (S0)"
                        for role, c in data.get("ootx", {}).items():
                            if role in ("A", "B"):
                                _state["cal"][role] = {**c, "role": role, "received": now}
        except (OSError, ValueError):
            pass
        time.sleep(0.05)


def snapshot():
    now = time.monotonic()
    with _lock:
        angles = dict(_state["angles"]) if _state["angles"] else None
        cal = {r: dict(v) for r, v in _state["cal"].items()}
        age = round((now - _state["angle_time"]) * 1000) if angles else None
        source = _state["source"]
        transport = _state["transport"]
    for value in cal.values():
        value["age_ms"] = round((now - value.pop("received")) * 1000)
    return {"angles": angles, "age_ms": age, "source": source,
            "transport": transport, "cal": cal}


HTML = r"""<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>DIY tracker relative bearings</title><style>
:root{color-scheme:dark}*{box-sizing:border-box}html,body{height:100%;margin:0}body{background:#0d1117;color:#c9d1d9;font:13px ui-monospace,Menlo,Consolas,monospace;display:flex;flex-direction:column}
header{display:flex;align-items:center;gap:12px;padding:10px 16px;background:#161b22;border-bottom:1px solid #30363d;flex-wrap:wrap;font-variant-numeric:tabular-nums}h1{font-size:14px;margin:0}.sp{flex:1}.badge{min-width:175px;text-align:center;padding:5px 10px;border:1px solid #6e2530;border-radius:14px;color:#f85149}.ok{border-color:#238636;color:#3fb950}
select,button{background:#21262d;color:#c9d1d9;border:1px solid #30363d;border-radius:5px;padding:5px 9px;font:inherit}button{cursor:pointer}button:hover{border-color:#58a6ff}
main{flex:1;min-height:0;display:grid;grid-template-columns:310px 1fr;gap:12px;padding:12px}.panel{background:#0f141a;border:1px solid #30363d;border-radius:8px;padding:12px;min-height:0}.panel h2{font-size:11px;text-transform:uppercase;color:#8b949e;margin:0 0 9px}table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}td{padding:4px;border-bottom:1px solid #21262d}td:last-child{text-align:right;color:#e6edf3;font-weight:700}.plots{display:grid;grid-template-columns:1fr 1fr;gap:10px;min-height:0}.plot{position:relative;background:#090d12;border:1px solid #21262d;border-radius:7px;min-height:260px}.plot span{position:absolute;left:8px;top:7px;color:#8b949e}canvas{width:100%;height:100%;display:block}.note{color:#d29922;line-height:1.5;margin-top:12px}@media(max-width:850px){main{grid-template-columns:1fr}.plots{min-height:600px}}
</style></head><body><header><h1>DIY TRACKER · RELATIVE BEARINGS</h1><span id="conn" class="badge">waiting for ESP32</span><label>diode <select id="sensor"><option>0</option><option>1</option><option>2</option><option>3</option><option>4</option></select></label><button id="zero">Zero here</button><button id="clear">Clear trails</button><span class="sp"></span><span id="source"></span></header>
<main><section class="panel"><h2>Relative to zero</h2><table id="values"></table><h2 style="margin-top:18px">OOTX</h2><table id="ootx"></table><div class="note">This view uses only ESP32 bearing data. It shows relative angular movement immediately. Metric x/y/z requires the fixed pose of both base stations so their rays can be triangulated.</div></section><section class="plots"><div class="plot"><span>Base A · Δaxis 0 / Δaxis 1</span><canvas id="a"></canvas></div><div class="plot"><span>Base B · Δaxis 0 / Δaxis 1</span><canvas id="b"></canvas></div></section></main>
<script>
const $=id=>document.getElementById(id),R2D=180/Math.PI;let latest=null,origin=null,trails={A:[],B:[]},lastT=null;
function bit(v,i){return(v>>i)&1}function fmt(v){return v==null?'—':v.toFixed(4)+'°'}function sample(m,i,b){return[m['a'+b+'0'][i]*R2D,m['a'+b+'1'][i]*R2D]}
function zero(){if(!latest)return;const i=+$('sensor').value;origin={A:sample(latest,i,'A'),B:sample(latest,i,'B')};trails={A:[],B:[]};lastT=null;render()}
function fit(c){const d=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;if(c.width!==w*d||c.height!==h*d){c.width=w*d;c.height=h*d}const g=c.getContext('2d');g.setTransform(d,0,0,d,0,0);return[g,w,h]}
function plot(id,pts){const[g,w,h]=fit($(id));g.clearRect(0,0,w,h);const pad=30,cx=w/2,cy=h/2,max=Math.max(.05,...pts.flatMap(p=>p.map(Math.abs))),s=Math.min(w,h-20)/(2.4*max);g.strokeStyle='#30363d';g.beginPath();g.moveTo(pad,cy);g.lineTo(w-pad,cy);g.moveTo(cx,pad);g.lineTo(cx,h-pad);g.stroke();g.fillStyle='#8b949e';g.fillText(max.toFixed(2)+'°',cx+4,pad+8);let old=null;g.strokeStyle='#58a6ff';g.lineWidth=2;for(const p of pts){const q=[cx+p[0]*s,cy-p[1]*s];if(old){g.beginPath();g.moveTo(...old);g.lineTo(...q);g.stroke()}old=q}if(old){g.fillStyle='#3fb950';g.beginPath();g.arc(...old,5,0,7);g.fill()}}
function render(){if(!latest||!origin)return;const i=+$('sensor').value,A=sample(latest,i,'A'),B=sample(latest,i,'B'),dA=A.map((v,k)=>v-origin.A[k]),dB=B.map((v,k)=>v-origin.B[k]),vA=bit(latest.haveA,i),vB=bit(latest.haveB,i);if(latest.t!==lastT){if(vA)trails.A.push(dA);if(vB)trails.B.push(dB);lastT=latest.t;for(const r of ['A','B'])if(trails[r].length>3000)trails[r].shift()}$('values').innerHTML=`<tr><td>S${i} complete A / B</td><td>${vA?'yes':'no'} / ${vB?'yes':'no'}</td></tr><tr><td>A Δaxis 0 / 1</td><td>${fmt(dA[0])} / ${fmt(dA[1])}</td></tr><tr><td>B Δaxis 0 / 1</td><td>${fmt(dB[0])} / ${fmt(dB[1])}</td></tr><tr><td>masks A / B</td><td>${latest.haveA.toString(2).padStart(5,'0')} / ${latest.haveB.toString(2).padStart(5,'0')}</td></tr><tr><td>serial A / B</td><td>${latest.serialA} / ${latest.serialB}</td></tr>`;plot('a',trails.A);plot('b',trails.B)}
$('zero').onclick=zero;$('clear').onclick=()=>{trails={A:[],B:[]};render()};$('sensor').onchange=()=>{origin=null;zero()};
const es=new EventSource('/stream');es.onerror=()=>{$('conn').textContent='web connection lost';$('conn').className='badge'};es.onmessage=e=>{const d=JSON.parse(e.data);if(d.angles){latest=d.angles;if(!origin)zero();const live=d.age_ms<800;$('conn').textContent=live?`angles live · ${d.age_ms} ms`:`angles stale · ${d.age_ms} ms`;$('conn').className='badge '+(live?'ok':'');$('source').textContent=d.source?`ESP ${d.source} · ${d.transport}`:'';if(d.transport==='HTTP fallback (S0)'&&$('sensor').value!=='0'){$('sensor').value='0';origin=null;zero()}}let o='';for(const r of ['A','B']){const c=d.cal[r];o+=`<tr><td>base ${r}</td><td>${c?c.serial+' · mode '+c.mode+' · '+c.age_ms+' ms':'waiting for OOTX'}</td></tr>`}$('ootx').innerHTML=o;render()};window.onresize=render;
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_args): pass
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = HTML.encode(); self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8"); self.send_header("Cache-Control", "no-store"); self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body); return
        if self.path == "/stream":
            self.send_response(200); self.send_header("Content-Type", "text/event-stream"); self.send_header("Cache-Control", "no-cache"); self.send_header("Connection", "keep-alive"); self.end_headers()
            try:
                while True:
                    self.wfile.write(("data: "+json.dumps(snapshot())+"\n\n").encode()); self.wfile.flush(); time.sleep(.05)
            except (BrokenPipeError, ConnectionResetError): pass
            return
        self.send_response(404); self.end_headers()


def main():
    global ESP_TARGET
    parser = argparse.ArgumentParser(description="ESP-only relative Lighthouse bearing viewer")
    parser.add_argument("--esp-ip", default=ESP_TARGET,
                        help="ESP32 address; default broadcasts discovery on the local network")
    args = parser.parse_args()
    ESP_TARGET = args.esp_ip
    threading.Thread(target=udp_thread, daemon=True).start()
    threading.Thread(target=announce_thread, daemon=True).start()
    if ESP_TARGET != "255.255.255.255":
        threading.Thread(target=http_thread, daemon=True).start()
    server = ThreadingHTTPServer(("0.0.0.0", WEB_PORT), Handler)
    print(f"ESP-only relative viewer: http://0.0.0.0:{WEB_PORT}")
    print(f"announcing listener to {ESP_TARGET}:8051; awaiting angles on udp/{UDP_PORT}")
    server.serve_forever()


if __name__ == "__main__": main()
