# Lighthouse Tracker

A from-scratch **SteamVR / HTC Vive Lighthouse V1** positional tracker: custom PCBs
carrying **TS4231** optical receivers, STM32 firmware that decodes the base stations'
sweep timing into calibrated bearings, an ESP32 that bridges them onto WiFi, and PC
tools that survey the room and solve the pose.

Built for the **IdeenExpo 2026** exhibition (tracking BILBO robots on a 3 × 3 m
testbed), but the boards and firmware are independent of that application.

> **Status.** End-to-end works: all sensors configure and capture, both base stations
> are identified by their OOTX serial and factory-calibrated, per-diode bearings are
> streamed to the PC at ~20 Hz, and `software/tracker_solver.py` triangulates them into
> a live pose. The `bilbo_lighthouse_tracker_v1` board is the reference target for the
> firmware; the larger `_top` board is laid out but its firmware pin map is not yet
> written. See [Known gaps](#known-gaps).

---

## How it works

Pose solving happens **on the PC**, libsurvive/hivetracker style. The tracker only
decodes and streams angles — that is a deliberate change from an earlier on-chip PnP
solver, which diverged because the photodiodes are coplanar (see
[Coplanarity](#coplanarity-the-one-real-design-limitation)).

```
Lighthouse V1 base stations (2×, optically synced)
        │  IR sync flash + rotating laser sweep, 60 Hz
        ▼
TS4231 ×5  ──E (envelope)──►  STM32F411  ── decode ─────────────┐
BPW34S photodiodes                        pulse pairing,        │
                                          sync/sweep classify,  │
                                          OOTX + factory cal,   │
                                          calibrated bearings   │
                                                                │ UART 115200
                                                                │ framed binary
                                                                ▼
                                                            ESP32-S3
                                                    ┌───────────┴───────────┐
                                          UDP :8052 │                       │ HTTP :80
                                          bearings  ▼                       ▼ dashboard
                                                   PC                  browser
                                       ┌────────────┴────────────┐
                          survey :8051 │                         │ solver :8556
                     calibration_app.py│                         │tracker_solver.py
                     (base poses in    │                         │(triangulate + Kabsch
                      testbed frame)   └─────────────────────────┘ → 6-DoF pose)
```

The **survey** (where the base stations are, in testbed coordinates) is measured once
with a reference Vive Tracker 2.0 at a known mount pose, then broadcast on UDP. It is a
property of the room, not of the robot, so one broadcast serves every tracker.

---

## Repository layout

```
electronics/  KiCad 10 projects (schematics + layouts)
  bilbo_lighthouse_tracker_v1/        60×60 mm, 5 diodes, STM32 + ESP32 + battery  ← firmware target
  bilbo_lighthouse_tracker_top/       100×70 mm robot top plate, 4 diodes + RGB
    bilbo_lighthouse_tracker_top_100/   the 100 mm revision (parent dir = 108 mm rev)
  external_vive_tracker/              22×9 mm satellite sensor board
  vive_tracker_coordinate_system/     v1 schematic, new layout not started
firmware/
  tracker_stm32/                      STM32CubeIDE project (the tracker itself)
  esp32/tracker_esp32/                Arduino sketch (UART bridge, WiFi, dashboard)
software/                             PC-side survey, calibration and solver tools
material/datasheets/                  TS4231 + Vive datasheets and guidelines
```

Folder names follow the same convention as `projects/bilbolab`: `electronics/` is PCB
work, `firmware/` is embedded code, `software/` is host code, `material/` is downloaded
reference material. There is no `hardware/` folder because there is no mechanical CAD
yet — that is the slot it would go in (mounts, enclosures), matching
`bilbolab/robots/*/hardware/`.

---

## Electronics

Four KiCad projects. All use the same sensor front end: an **Osram BPW34S** PIN
photodiode into a **Triad Semiconductor TS4231** light-to-digital converter, which
outputs a clean digital *envelope* (E) pulse for every optical pulse it sees. The
TS4231 footprint and symbol are vendored in
`electronics/bilbo_lighthouse_tracker_v1/lib/`.

| Board | Size | Layers | Sensors | MCU | State |
|---|---|---|---|---|---|
| `bilbo_lighthouse_tracker_v1` | 60 × 60 mm | 4 | 5 | STM32F411CEU6 + ESP32-S3 | routed; the firmware targets this board |
| `bilbo_lighthouse_tracker_top` | 108 × 70 mm, 45 × 40 cutout | 4 | 4 + 4 external | STM32F411CEU6 | routed |
| └ `..._top_100` | 100 × 70 mm, same cutout | 4 | 4 | STM32F411CEU6 | routed |
| `external_vive_tracker` | 22 × 9 mm | 2 | 1 | — | routed |
| `vive_tracker_coordinate_system` | — | 4 | 5 | STM32F411CEU6 + ESP32-S3 | schematic only |

### `bilbo_lighthouse_tracker_v1` — the reference board

A self-contained, battery-powered tracker. **This is what the firmware in
`firmware/` is written for**; the pin maps below were read back out of the schematic
and match `firmware.cpp` and `tracker_esp32.ino` exactly.

**Sensing** — 5 × TS4231 + BPW34S in a coplanar cross, 26 mm arms plus a centre diode:

```
              Q5  (U6, ch1)                y
               ●                           ▲
               │                           │
   Q2 ●────────●────────● Q4               └──► x
  (U3,ch2)   Q1 ●      (U5,ch3)
             (U2,ch5)   │            26 mm between the centre
               ●                     diode and each arm
              Q3  (U4, ch4)
```

**STM32F411CEU6** @ 100 MHz (25 MHz HSE crystal, PLL M12/N96/P2):

| Sensor | Firmware idx | Sch. net | E pin (envelope) | Timer channel | D pin |
|---|---|---|---|---|---|
| U6 / Q5 | 0 | `TS4231_1` | PA5 | TIM2_CH1 (AF1) | PA4 |
| U3 / Q2 | 1 | `TS4231_2` | PB3 | TIM2_CH2 (AF1) | PA15 |
| U5 / Q4 | 2 | `TS4231_3` | PB10 | TIM2_CH3 (AF1) | PB2 |
| U4 / Q3 | 3 | `TS4231_4` | PA3 | TIM2_CH4 (AF1) | PB13 |
| U2 / Q1 | 4 | `TS4231_5` | PA0 | TIM5_CH1 (AF2) | PB12 |

Other STM32 pins: **USART1** PA9/PA10 (hard-wired on-board to the ESP32),
**USART6** PA11/PA12 (broken out for a Raspberry Pi — not used by the firmware yet),
**SWD** PA13/PA14, **I2C1** PB6/PB7 (EEPROM), **LED** PB4.

**ESP32-S3-WROOM-1**: IO5 → STM32 PA10 (RX), IO6 ← STM32 PA9 (TX), IO12 → WS2812-2020
RGB LED, IO4 user LED, IO17/IO18 I²C, IO9/IO10 a second UART broken out to a connector,
USB D±. The STM32↔ESP32 link is a board trace — no jumper wires needed.

**Power**: USB-C (GCT USB4105-GF-A) with a USBLC6-2SC6 ESD array → **BQ25185** single-cell
Li-ion charger → **AP2112K-3.3** LDO, plus a JST-PH battery connector and a JS102011SAQN
slide switch. Status LEDs for charge, power, and one user LED per MCU.

**Connectors**: JST-GH 1×4 for `UART_STM`, `UART_ESP`, `SWD`, `I2C_ESP32`; a 2-pin 3V3
header; 4 × M2.5 mounting holes. An **M24512** 512 kbit I²C EEPROM sits on I2C1 for
per-board data (unused by the current firmware).

### `bilbo_lighthouse_tracker_top` — robot top plate

A larger plate meant to bolt onto the robot, with a 45 × 40 mm cutout. STM32 only — it
expects an ESP32 or Pi over the UART connector. Four on-board sensors at **±46 mm in x,
±31 mm in y** (100 mm revision; ±50 × ±31 on the 108 mm revision), a wider baseline than
v1 but still coplanar.

Extras over v1: **TPS61023** boost to 5 V feeding four **APA102** RGB LEDs on SPI2
(PB13 SCK / PB15 MOSI) through an **SN74LVC2T45** level shifter, and a **TC2030-IDC-NL**
Tag-Connect debug footprint instead of a JST SWD connector.

Sensor pin map (identical on both revisions, and **different from v1** — the current
firmware will not run here unmodified):

| Sensor | E pin | Timer channel | D pin |
|---|---|---|---|
| on-board 1 | PB3 | TIM2_CH2 | PB5 |
| on-board 2 | PA5 | TIM2_CH1 | PA6 |
| on-board 3 | PB10 | TIM2_CH3 | PA15 |
| on-board 4 | PA3 | TIM2_CH4 | PA4 |
| external 1 | PA11 | TIM1_CH4 | PA12 |
| external 2 | PA0 | TIM5_CH1 | PB0 |
| external 3 | PA1 | TIM5_CH2 | PB1 |
| external 4 | PA8 | TIM1_CH1 | PB14 |

USART1 PA9/PA10, SWD PA13/PA14, I2C1 PB6/PB7, user LED PC15.

The **108 mm revision** carries four `EXT_TRACKER` JST-GH connectors for satellite sensor
boards. The **100 mm revision** drops those connectors, but the eight external-sensor nets
are still assigned to MCU pins in its schematic.

### `external_vive_tracker` — satellite sensor

A 22 × 9 mm, 2-layer stub: one TS4231 + BPW34S and a JST-GH 1×4 (3V3, GND, E, D) that
plugs into an `EXT_TRACKER` connector on the top board. Two M2.5 holes. This is how you
break coplanarity — see below.

### `vive_tracker_coordinate_system`

A copy of the v1 schematic under a new name, intended as a fixed board that defines the
testbed coordinate origin. **The layout has not been started** (the `.kicad_pcb` is empty).

### Coplanarity: the one real design limitation

Every board places all its photodiodes in a single plane. A single base station then
cannot distinguish a pose from its mirror twin, and even with two bases the 5-point PnP
is poorly conditioned. Two things follow:

1. The current pipeline sidesteps it by **triangulating each diode from two bases**
   (well conditioned) and rigid-fitting the known cross, rather than solving PnP.
2. **The fix for the next board is a non-coplanar sensor layout** — lift at least one
   diode out of the plane, or place a couple of `external_vive_tracker` boards at
   different heights.

---

## Firmware

### STM32 (`firmware/tracker_stm32/`)

STM32CubeIDE project. CubeMX owns `Core/` and `Drivers/`; **all tracking logic is C++
under `firmware/`** and is entered from `main.c` via a single C-linkage `firmware()` call
that runs a cooperative, never-blocking super-loop.

All capture timers run at prescaler 0 on the 100 MHz clock in 32-bit mode → **1 tick =
10 ns**. Each TS4231's E pin is on a timer input-capture channel (both edges); the D pin
is plain GPIO, used only during the config handshake.

```
firmware/tracking/ts4231.{h,cpp}          bit-banged E/D bring-up handshake (config word
                                          0x392B) → Watch mode, then E → timer input
                                          capture; edge timestamps into a lock-free ring
        │ raw envelope edge timestamps
        ▼
firmware/tracking/lighthouse_sensor.{h,cpp}
                                          pairs edges by DURATION (short = pulse, long =
                                          gap — self-syncing, survives a dropped edge),
                                          classifies sync vs sweep, decodes the sync's
                                          {skip, data, axis} bits, assigns base A/B,
                                          computes sync→sweep dt
        │ sync data bits             │ dt per (base, axis)
        ▼                            ▼
firmware/tracking/ootx_decoder.{h,cpp}   firmware/tracking/base_station.{h,cpp}
  bit stream → frame → CRC32 →             parses the 33-byte OOTX payload into per-rotor
  base serial + 33-byte payload            factory calibration; dt → calibrated angle
        ▼                            ▼
firmware/firmware.cpp                     owns 5 sensors + 2 OOTX decoders + 2 base infos;
                                          identifies bases by SERIAL (not sync order);
                                          streams MsgAngles ~20 Hz + MsgStatus 1 Hz;
                                          LED heartbeat (fast = ≥1 sensor watching)
```

`firmware/communication/uart_communication.{h,cpp}` is an interrupt-driven, ring-buffered,
**multi-link** bus: `addLink(&huartN, USARTn_IRQn)` registers a UART, TX broadcasts to all
links, RX from any link dispatches to one handler. Only USART1 is registered today.

`firmware/tracking/tracker_pose.{h,cpp}` and `pose_math.h` are the **retired on-chip
Levenberg-Marquardt PnP solver**. Nothing includes them any more; they are kept for
reference.

#### Wire protocol (`firmware/communication/messages.h`)

`messages.h` is the single source of truth, shared by the firmware, the ESP32 sketch, and
any Python host. Frame:

```
0xAA 0x55 | type(1) | len_lo len_hi | payload[len] | crc8(poly 0x07 over type..payload)
```

Payloads are packed little-endian structs; the header comments carry the matching Python
`struct` format strings.

| Type | Dir | Struct | Python fmt | Contents | Live? |
|---|---|---|---|---|---|
| `Debug`/`Init`/`LogStatus` 0x01–03 | →host | ASCII | — | levelled text logs | yes |
| `Sample` 0x10 | →host | `MsgSample` | `<I3f4fBBHHBBBB` | solved pose + per-diode masks | **no** (pose moved to PC) |
| `Status` 0x11 | →host | `MsgStatus` | `<III` `<7f` `BBH` `II` | 1 Hz: base serials, flags, drop counters | yes |
| `Angles` 0x12 | →host | `MsgAngles` | `<3I20fBBH` | 5 sensors × 2 bases × 2 rotors, calibrated (rad) | yes |
| `SetBaseB` 0x20 | host→ | `MsgPose` | `<7f` | base B pose in base-A frame | **no handler** |
| `SetWorldA` 0x21 | host→ | `MsgPose` | `<7f` | base A pose in world frame | **no handler** |

`Sample`, `SetBaseB` and `SetWorldA` are left in place because the ESP32 still understands
them and they are the natural interface if on-chip solving ever returns.

#### Lighthouse V1 protocol notes (hard-won)

- **The TS4231 must see IR light before it can be configured** (datasheet §7). With no base
  powered, configuration never succeeds. `TS4231::poll()` retries on a timer and self-heals;
  `BUS_FAIL` / `WATCH_FAIL` / `UNKNOWN(noise)` at startup are normal — light landing
  mid-handshake — and the retry eventually lands in a clean gap.
- E and D must be **floating** (no pull-ups), per the datasheet.
- Sync pulse width encodes `code = skip*4 + data*2 + axis`: **bit0 = axis** (which rotor),
  **bit1 = data** (the OOTX bit), **bit2 = skip** (this base sits out this cycle). Swapping
  axis and data silently breaks OOTX.
- Two synced bases (modes `b`/`c`) emit sync A then sync B ~400 µs apart. Both must be
  optically synced or sync-cabled; two bases both in mode `A` will not decode.
- **Base identity comes from the OOTX serial, not from sync order.** A base seen *alone* is
  always the "first sync" and would read as A, so sync order flips depending on what the
  tracker faces. The firmware learns each serial at runtime (slave from the 2nd sync, master
  from slot 0 while both are visible), keeps **A = master**, and falls back to sync order
  until the serials are known.
- The sweep belongs to the base whose sync had `skip == 0`; the angle is proportional to
  `sweep_t − that base's sync_t`.
- **The 33-byte OOTX payload is interleaved per field**, not array-of-structs: `fcal_0_x`
  then `fcal_1_x` for phase(6/8), tilt(10/12), curve(16/18), gibphase(23/25), gibmag(27/29);
  unlock@14, hw@15, accel@20-22, mode@31, faults@32. CRC32 poly 0xEDB88320; floats are
  IEEE-754 half precision.
- Nominal angle: 60 Hz rotor, on-axis sweep ≈ 4000 µs after sync →
  `angle_rad = (dt_ticks − 400000) · 2π·60/100e6`, minus the per-rotor `phase`. The firmware
  applies phase only; the **full tilt/curve/gibbous correction is applied on the PC**, where
  it is testable (`software/tracker_solver.py`, `CALIB`).
- The two bench base stations: `EA0E39C9` (mode b) and `F9AEECB4` (mode c), firmware 0x6D06.

#### Build and flash

Open `firmware/tracker_stm32/` in **STM32CubeIDE** and build/flash over ST-Link, or
`cd firmware/tracker_stm32/Debug && make -j`.

**This project was originally generated for IAR EWARM and hand-converted to CubeIDE**, so
several things CubeMX would normally provide were added by hand — keep them:
the `STM32F411xE` and `USE_HAL_DRIVER` defines; the CMSIS include paths
(`Drivers/CMSIS/Include`, `Drivers/CMSIS/Device/ST/STM32F4xx/Include`); the HAL `Src` folder
as a build source; the **GCC** startup file `Startup/startup_stm32f411ceux.s`; and
`Core/Src/syscalls.c` + `sysmem.c`.

When you add a **new** `.cpp`, **refresh the project (F5)** before building, or CubeIDE will
not regenerate the per-folder `subdir.mk` and you get undefined-reference link errors.

Quick syntax check of one translation unit without the IDE:

```bash
arm-none-eabi-g++ -mcpu=cortex-m4 -std=gnu++14 -DSTM32F411xE -DUSE_HAL_DRIVER \
  -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -Wall -fsyntax-only \
  -I Core/Inc -I Drivers/STM32F4xx_HAL_Driver/Inc \
  -I Drivers/CMSIS/Device/ST/STM32F4xx/Include -I Drivers/CMSIS/Include -I firmware \
  firmware/<file>.cpp
```

Note that `printf` is newlib-nano, which has **no `%f`** — the text loggers use scaled
integers on purpose. Binary telemetry carries real float32.

### ESP32 (`firmware/esp32/tracker_esp32/`)

An Arduino sketch. Flash with the Arduino IDE or `arduino-cli`; the only extra dependency is
**ArduinoJson v7** from the Library Manager.

It does four things:

1. **UART bridge.** `Serial1` on RX = IO6, TX = IO5 @ 115200 (matching the v1 board traces).
   Parses the frame protocol, decodes `Status`/`Angles`/`Sample` and prints them, and
   forwards USB bytes straight back to the STM32 so a PC can inject config frames.
2. **Survey receiver.** Joins WiFi (STA; `WIFI_SSID`/`WIFI_PASS` at the top of the `.ino`),
   listens on **UDP :8051** for the PC's `vive-lighthouse-survey/1` JSON and relays it to the
   STM32 as `SetWorldA(0x21)` and `SetBaseB(0x20)`. Re-sending every datagram is harmless and
   configures an STM32 that booted late.
3. **Angle forwarder.** Repackages each `MsgAngles` as `vive-tracker-angles/1` JSON and sends
   it (≤50 Hz) to **UDP :8052** on whoever last published the survey — this is what feeds the
   PC solver.
4. **Dashboard** at `http://tracker.local/` (mDNS) or `http://<esp-ip>/`, on the built-in
   `WebServer`. `/data` is JSON (survey freshness, reported pose, base ids, drop counters),
   `/log` is plain text; the page polls both, draws a 3 × 3 m top-down map, and shows a
   level-coloured log of STM32 and ESP messages. The **WS2812b on IO12** shows how many
   diodes currently see both bases (blue idle, red 0, orange 1, yellow 2, green 3+).

> If you run **several** trackers on one network, give each a distinct `MDNS_HOST`
> (`tracker1`, `tracker2`, …) or the `.local` names collide.

The sketch mirrors the structs and CRC8 from `messages.h` by hand — **keep the two in sync.**

---

## PC software (`software/`)

Two jobs: measure where the base stations are (the *survey*), and turn streamed bearings
into a pose. `software/README.md` has the full detail; the short version:

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r software/requirements.txt   # numpy + pyyaml + matplotlib
pip install pysurvive                      # the recommended backend
```

| File | What it is |
|---|---|
| `calibration_app.py` | **Main tool.** Browser app (stdlib `http.server` + SSE, no npm) on :8555 — live 3D + plane views of every device, interactive testbed calibration, *Save to config*, and **Publish** to broadcast the survey. |
| `tracker_solver.py` | **The solver.** Hears the survey (:8051) and the bearings (:8052), triangulates each diode from the two bases, Kabsch-fits the known sensor cross → full pose, serves a live 3D view on :8556, optionally broadcasts `vive-tracker-pose/1`. |
| `core.py` | Shared geometry, config loading, network payload format (pure numpy). |
| `sources.py` | The two backends behind one interface (`OpenVRSource` / `LibsurviveSource`). |
| `discover.py` | List devices and ids. **Run this first.** |
| `survey.py` / `stream.py` | Headless one-shot survey / continuous UDP publisher. |
| `visualize.py` | Quick matplotlib top-down sanity plot. |
| `solve_from_angles.py` | Debug: triangulate from streamed angles, search the angle convention, print positions. |
| `pysurvive_smoketest.py` | Confirm the pysurvive bindings receive live pose data. |
| `pi_receiver_example.py` | Reference only — how a Raspberry Pi would consume the survey. |
| `triad_openvr.py` | Vendored [triad_openvr](https://github.com/TriadSemi/triad_openvr) wrapper (openvr backend only). |
| `config.json` / `config.example.json` | Device ids, reference-tracker mount pose, network settings. |
| `viz_config.yaml` | Testbed size, grid, and network block for `calibration_app.py`. |

### Backends

| | `openvr` (SteamVR) | `libsurvive` (pysurvive) — recommended |
|---|---|---|
| Steam running? | constantly | no |
| Null-HMD driver hack? | yes | no |
| Headless on the testbed PC? | awkward | yes |
| Status | proven (ran on Windows) | in use; some `[VERIFY]` notes remain in `sources.py` |

libsurvive **caches the lighthouse poses** in `$XDG_CONFIG_HOME/libsurvive/` and reuses them
— it does *not* notice that you moved a base station. After moving one, hit
**↻ Force libsurvive recalibrate** in the app (or start with `--force-calibrate`).

### Network schemas and ports

| Port | Direction | Schema | Payload |
|---|---|---|---|
| 8051 | PC → all trackers (broadcast) | `vive-lighthouse-survey/1` | `base_A.in_world`, `base_B.in_A`, `tracker.in_world`, all as `{quat_wxyz, pos_xyz}` in metres |
| 8052 | ESP32 → PC | `vive-tracker-angles/1` | `serialA`, `serialB`, `aA0/aA1/aB0/aB1[5]` (rad), `haveA`/`haveB` bitmasks |
| 8053 | PC → network (optional) | `vive-tracker-pose/1` | the solved tracker pose |
| 8555 | browser | — | calibration app |
| 8556 | browser | — | solver's live 3D view |
| 80 | browser | — | ESP32 dashboard |

---

## Bring-up, end to end

1. Power two Lighthouse V1 base stations in modes `b`/`c` (or sync-cabled), pointing at the
   testbed.
2. **Survey the room.** Mount the reference Vive Tracker 2.0 at a known testbed pose, run
   `python software/calibration_app.py`, open `http://<host>:8555`, apply the mount pose (or
   run the multi-point fit), **Save to config**, then **Publish**.
3. **Power the tracker board.** The LED heartbeat goes fast once at least one TS4231 is in
   Watch mode. Over USB you should see `BASE A id=…` / `BASE B id=…` within a few seconds —
   that is OOTX decoding, and it is the proof that sync decoding is correct.
4. **Check the ESP32.** Open `http://tracker.local/`; the survey should show as fresh, and the
   RGB LED should go green once 3+ diodes see both bases.
5. **Run the solver.** `python software/tracker_solver.py`, open `http://<host>:8556`.

Two things to verify once, at first bring-up:

- **A/B correspondence.** `SetWorldA` must carry the pose of the base the *firmware* calls A.
  The firmware reports `baseA_id` in its `Status`; the host picks A/B by `base_A_name` /
  `base_B_name` in `config.json` (default `LH0`/`LH1`). If they disagree, swap the two names.
- **Angle convention.** `tracker_solver.py` searches 16 sign/swap conventions and keeps the
  one whose rays actually meet. A pure smallest-gap search can lock onto a mirror solution at
  some geometries, so put the tracker on a known point, set `LOCK_REF_POS` to it, note the
  convention it prints, and hardcode that in `LOCK_CONV`.

---

## Known gaps

- **The `_top` board has no firmware.** Its sensor pin map differs from v1 (8 channels across
  TIM1/TIM2/TIM5, different D pins, LED on PC15) and `firmware.cpp` hardcodes the v1 map.
- **`vive_tracker_coordinate_system` has no layout** — the schematic is a copy of v1 and the
  `.kicad_pcb` is empty.
- **Body-frame convention.** `SENSOR_BODY` in `tracker_solver.py` (and the retired
  `tracker_geom` in `firmware.cpp`) indexes the cross as idx0 = (+26, 0), idx1 = (0, +26),
  idx2 = (0, −26), idx3 = (−26, 0), idx4 = centre. On the v1 PCB, firmware index 0 sits on the
  board's **y** axis and indices 1/2 on **x** — i.e. the solver's body frame is the board frame
  yawed 90°. The shape is identical so position is unaffected, but **absolute yaw will read
  90° off** unless that offset is intended. Worth confirming against ground truth.
- **`SetBaseB` / `SetWorldA` do nothing on the STM32.** The frames arrive and the UART layer
  parses them, but `firmware.cpp` never calls `setMessageHandler`, so the payloads are dropped.
  Likewise `MsgSample` is never emitted, so the ESP32 dashboard's pose map stays empty. Both
  are consequences of moving the solver to the PC; remove the dead paths or wire them up.
- **USART6 (Raspberry Pi link) is broken out on v1 but not enabled.** To add it: enable USART6
  async 115200 8N1 in `tracker_stm32.ioc` and regenerate; add `extern UART_HandleTypeDef huart6;`
  and `comm.addLink(&huart6, USART6_IRQn);` in `firmware.cpp`; add a `USART6_IRQHandler` calling
  `uartCommOnIrq(&huart6)` in `Core/Src/stm32f4xx_it.c`.
- **WiFi credentials are hardcoded** at the top of `tracker_esp32.ino` and will be committed with
  this repo. Move them to a gitignored header before this goes anywhere public.
- **The sensor arrays are coplanar.** See [above](#coplanarity-the-one-real-design-limitation);
  the next board revision should break the plane.

---

## References

`material/datasheets/` holds the local copies:

- `TS4231.pdf` — Triad Semiconductor TS4231 datasheet (the bring-up handshake and bus states
  are §7).
- `ts4231_design_guidelines.pdf` — photodiode front-end layout guidance.
- `HTC_Vive_Tracker(2018)_Developer+Guidelines_v1.0.pdf`, `Vive_User_Guide.pdf` — reference
  tracker and base station documentation.

The TS4231 bring-up sequence is a port of Triad Semiconductor's reference library
(© 2017 Triad Semiconductor, author John Seibel). The decode and solve approach follows
[libsurvive](https://github.com/cntools/libsurvive) and
[HiveTracker](https://github.com/HiveTracker/HiveTracker).
