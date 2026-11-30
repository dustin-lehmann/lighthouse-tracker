# Lighthouse Survey (PC side)

Tools to **calibrate the testbed frame**, **measure where the Lighthouse base
stations are in it**, and **publish that over the network**, for the BILBO
Lighthouse Tracker (IdeenExpo 2026).

A reference **Vive Tracker 2.0 (2018)** is mounted at a *known* pose in the
testbed. The tracking backend gives the poses of the tracker **and** the base
stations in one (arbitrary) frame; the mounted tracker is the bridge that rebases
everything into your testbed frame. The result is streamed as UDP/JSON.

```
 Vive Tracker 2.0  ──(dongle/USB)──►  PC (one of two backends + these scripts)
   + 2 base stations                        │  computes base poses in testbed frame
                                            ▼
                                   UDP/JSON broadcast on the network
                                            │  (calibration_app.py "Publish", or stream.py)
                                            ▼
                            each robot's ESP32  ──(UART)──►  STM32 tracker
                            (relays as SetWorldA / SetBaseB)
```

This repo is the **PC half**. It broadcasts the survey; each robot's **ESP32**
receives it over WiFi and relays it to its STM32 over UART, mapping
`base_A.in_world → SetWorldA(0x21)` and `base_B.in_A → SetBaseB(0x20)` (see
`../firmware/.../messages.h` and `esp32/tracker_esp32/tracker_esp32.ino`). The
base survey is a property of the room, not the robot, so **one broadcast
configures every tracker**. `pi_receiver_example.py` shows an alternative
Pi-based consumer.

## The main tool: `calibration_app.py`

`calibration_app.py` is the interactive front-end. It serves a self-contained
browser app (stdlib `http.server` + SSE — **no npm, no web deps**) with a live 3D
view + X-Y / X-Z / Y-Z plane projections of every device, switchable between the
**raw** source frame and your **calibrated testbed** frame. From it you:

- pick (or auto-detect) the reference tracker and **Apply** its known mount pose, or
- run a **multi-point fit**: capture 3+ known floor points → a skew-free testbed
  frame, then read back the equivalent mount pose, and
- **Save to config** — writes `tracker_mount_in_testbed` into `config.json` so the
  survey/stream tools downstream use it, and
- **▷ Publish** — once calibrated, broadcast the base-station survey over UDP/JSON
  to the network (the header button turns green and pulses while live). The robots'
  ESP32s pick it up; re-calibrating while publishing pushes the new frame
  automatically. Target host/port/rate come from `viz_config.yaml`'s `network:`
  block. The publisher keeps running on the server even if you close the browser.

Testbed size, grid, and network settings live in `viz_config.yaml`. Currently uses
the **libsurvive** backend (talks to `pysurvive` directly).

### Recalibrating libsurvive

libsurvive caches the *lighthouse* poses (`XDG_CONFIG_HOME/libsurvive/`) and reuses
them on every run — it does **not** auto-detect a base station that has been moved.
After you physically move a base station, hit **↻ Force libsurvive recalibrate** in
the app (or start it with `python calibration_app.py --force-calibrate`). The button
re-execs the tracker with `--force-calibrate` so the lighthouse poses are solved
from scratch; the page drops to "recalibrating…", reconnects after ~10 s, waits for
the solution to converge, and then re-applies your testbed calibration
automatically. If the lighthouses haven't moved, don't bother — the cache is correct
and faster, and libsurvive refines it on startup anyway.

## Two backends

The headless survey/stream tools below produce the **same network output** with
either backend; pick with `backend` in the config or `--backend` on any script.
(`calibration_app.py` itself uses libsurvive.)

| | `openvr` (SteamVR) | `libsurvive` (pysurvive) — recommended |
|---|---|---|
| Steam running? | yes, constantly | no |
| Headset / null-HMD driver hack? | yes | no |
| Headless on the testbed PC? | awkward | yes |
| Status | proven (ran on Windows) | **not yet run on hardware here** — see [VERIFY] notes |

`libsurvive` removes the two things that made SteamVR annoying (Steam always-on +
the null-HMD driver). It needs an **initial calibration**: with the backend
running, wave the tracker through the volume once so it solves the base-station
poses; it caches them in `~/.config/libsurvive/` for next time.

## Files

| File | What it is |
|------|-----------|
| `calibration_app.py` | **Main tool.** Interactive browser calibration + live 3D/plane viz; Saves the mount pose to `config.json`. |
| `discover.py` | List devices + ids. **Run this first.** |
| `survey.py` | One-shot static survey → prints + writes `survey_result.json`. |
| `stream.py` | Continuously publish the survey over UDP (what the Pi listens for). |
| `visualize.py` | Live top-down x/z matplotlib plot of bases + tracker (lightweight sanity check). |
| `core.py` | Shared geometry + config + network payload (pure numpy). |
| `sources.py` | The two backends behind one interface (`OpenVRSource` / `LibsurviveSource`). |
| `triad_openvr.py` | **Not included.** The [triad_openvr](https://github.com/TriadSemi/triad_openvr) wrapper by Triad Semiconductor (openvr only): download it from their repository and place it in this folder. |
| `pysurvive_smoketest.py` | Confirm the pysurvive bindings receive live pose data. |
| `config.example.json` | Copy to `config.json` and fill in. |
| `viz_config.yaml` | Testbed size/grid/network for `calibration_app.py`. |
| `example_default.vrsettings` | Null-HMD SteamVR settings (openvr backend only). |
| `pi_receiver_example.py` | Reference only — runs on the Pi, not here. |
| `solve_from_angles.py` | Debug: triangulate diodes from streamed angles + surveyed base poses; searches the angle convention, prints positions. |
| `tracker_solver.py` | **PC-side solver (hivetracker-style).** Receives raw angles (UDP :8052) + survey (:8051), triangulates each diode, rigid-fits the sensor cross → full pose, serves a live 3D web view (:8556), optionally broadcasts the pose (`vive-tracker-pose/1`). The STM32 only streams angles. |

## Setup

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt        # numpy + pyyaml + matplotlib
```
Then install ONE backend:

**libsurvive (recommended):**
```bash
pip install pysurvive
# If no wheel matches your Python it builds from source (Linux is easy):
#   sudo apt install build-essential libusb-1.0-0-dev liblapacke-dev \
#                    libopenblas-dev zlib1g-dev cmake
# USB permissions: install libsurvive's udev rules (or run with sudo once to check).
```

**openvr (SteamVR):**
```bash
pip install openvr
# triad_openvr.py is not shipped here: get it from Triad Semiconductor's repository
curl -O https://raw.githubusercontent.com/TriadSemi/triad_openvr/master/triad_openvr.py
```
Then install SteamVR, and — with **no headset** — enable the *null HMD* driver:
merge the `steamvr` block of `example_default.vrsettings` into
`~/.steam/steam/config/steamvr.vrsettings` (`"requireHmd": false`,
`"forcedDriver": "null"`, `"activateMultipleDrivers": true`) and enable the
bundled null driver in `.../SteamVR/drivers/null/`.

## Usage

### Calibrate (main tool)

Run it on the tracking host — it binds all interfaces — and open the browser from
any machine on the network:

```bash
python calibration_app.py            # serves http://<host>:8555
```

Pick/auto-detect the reference tracker and **Apply**, or use the **multi-point
fit** (capture 3+ known floor points → skew-free), then **Save to config**.

### Headless survey + stream to the Pi

```bash
# 1. Devices visible? Read their ids/names.
python discover.py --backend libsurvive

# 2. Put the ids + tracker mount pose into config.json
#    (calibration_app's "Save to config" writes the mount pose for you).
cp config.example.json config.json     # then edit

# 3. One-shot survey (hold everything still).
python survey.py --config config.json

# 4. Or stream continuously for the Pi to pick up.
python stream.py --config config.json --print
```

`visualize.py --config config.json` gives a quick matplotlib top-down plot if you
just want a sanity check without the full browser app.

## Frames & the mount pose

- Leave `tracker_mount_in_testbed` at identity to get results in the **raw source
  frame** (`"frame": "steamvr"`) — fine for a first smoke test.
- Set it to the tracker's true pose in your testbed to get **testbed coordinates**
  (`"frame": "testbed"`). The tracker's *reported* origin is an internal point,
  not the mounting surface — fold that offset into the mount pose.
- Both backends use a right-handed frame in meters, but their **axis conventions
  differ from each other** — the mounted-tracker bridge cancels that out, so the
  testbed result is the same either way.

## Caveat for the firmware convention

The base-station poses use the **backend's** base-station axis convention. The
firmware models a base as looking along **+Z** (`tracker_pose.h`); libsurvive's
lighthouse frame looks along **−Z**. So a fixed rotation must be applied before
the values are firmware-correct — determine it empirically (compare the firmware's
solved pose to ground truth). The publisher applies a configurable
`network.base_axis_fix_quat` (in `viz_config.yaml`) to each base pose for exactly
this; it defaults to identity. Likely 180° about X (`[0,1,0,0]`) or Y
(`[0,0,1,0]`). That rotation is **backend-dependent** (openvr ≠ libsurvive).

**Also verify A/B matching at bring-up:** SetWorldA must carry the pose of the
base the *firmware* calls base A. The firmware identifies bases by OOTX serial and
reports `baseA_id` in its `Status`; the host picks A/B by `base_A_name`/
`base_B_name` (`config.json`, default `LH0`/`LH1`). If they don't correspond, swap
the two names. This is a one-time static check.

## Network message (`vive-lighthouse-survey/1`)

UDP datagram, JSON:

```jsonc
{
  "schema": "vive-lighthouse-survey/1",
  "t": 1750000000.0,           // unix time
  "frame": "testbed",          // or "steamvr" (= raw source frame)
  "valid": true,
  "n_bases": 2,
  "base_A": { "serial": "...", "in_world": {pose}, "in_A": {identity} },
  "base_B": { "serial": "...", "in_world": {pose}, "in_A": {pose} },
  "tracker": { "in_world": {pose} }
}
// pose = { "quat_wxyz": [w,x,y,z], "pos_xyz": [x,y,z] }   (meters)
// Pi mapping: base_A.in_world → SetWorldA(0x21),  base_B.in_A → SetBaseB(0x20)
```
