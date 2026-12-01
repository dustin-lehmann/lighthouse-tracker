# Lighthouse Tracker

A from-scratch **SteamVR / HTC Vive Lighthouse V1** positional tracker: custom PCBs
carrying **TS4231** optical receivers, STM32 firmware that decodes the base stations'
sweep timing into calibrated bearings, an ESP32 that bridges them onto WiFi, and PC
tools that survey the room and solve the pose.

Built for the **IdeenExpo 2026** exhibition (tracking BILBO robots on a 3 × 3 m
testbed), but the boards and firmware are independent of that application.

The reason for choosing Lighthouse over camera mocap or UWB is that **the tracking runs on
the agents, not in the infrastructure**: the base stations just broadcast light and never
know who is listening, so each robot solves its own pose, and the only thing that has to be
distributed to the fleet is where the base stations are. Adding the fiftieth robot costs one
more tracker board and nothing else. See
[Why this is a good fit for a multi-agent testbed](#why-this-is-a-good-fit-for-a-multi-agent-testbed).

> ### Status: the front end works, **the pose estimation does not yet**
>
> **Working.** All five TS4231 sensors configure and capture. The Lighthouse V1
> sync/sweep protocol decodes. Both base stations are identified by their OOTX serial
> and their factory calibration is parsed, and OOTX frames pass CRC32 on the bench.
> Calibrated per-diode bearings stream to the PC at ~20 Hz.
>
> **Decoder reworked, not yet verified on hardware.** A protocol review found that a
> passing OOTX CRC did *not* prove the decode correct: sync widths were decoded against a
> fixed reference (axis/skip bits flip depending on pulse width, i.e. on distance), sweeps
> were timed at the rising edge, diodes that see only one base were attributed to the
> wrong base, OOTX came from sensor 0 only and the PC calibration was hardcoded. These are
> fixed and covered by `make -C firmware/host_test`; see the V1 protocol notes under
> [Firmware](#firmware).
>
> **Not working.** `software/tracker_solver.py` produces a pose, but it is **not correct
> or stable enough to use**. Part of the cause may have been the decoder defects above;
> the downstream suspects (angle→ray convention, base-station survey, body-frame
> definition) are still open and listed under [Known gaps](#known-gaps).
>
> The `bilbo_lighthouse_tracker_v1` board is the reference target for the firmware; the
> larger `_top` board is laid out but has no firmware yet.

---

## Lighthouse in five minutes

*New to this? Start here. If you already know how Lighthouse works, skip to
[How this project works](#how-this-project-works).*

A **Lighthouse base station** is not a camera. It does not see anything. It is a
lighthouse in the literal sense: it sweeps light across the room on a fixed schedule,
and each sensor works out **where it is** from **when** the light reached it. That
inversion is the whole trick. It means the sensors can be dumb photodiodes, there is no
image processing anywhere, and — most importantly for a robot fleet — **every agent works
out its own pose independently**, which is what makes the approach scale
([why that matters](#why-this-is-a-good-fit-for-a-multi-agent-testbed)).

![How Lighthouse works](documentation/images/lighthouse-principle.svg)

### What the base station emits

A V1 base station contains an **omnidirectional infrared flash** and **two spinning
drums**, each throwing a flat line-laser plane. The drums spin at **60 Hz**, one sweeping
horizontally, one vertically. Every cycle it emits:

1. a **sync flash** that the whole room sees at once, then
2. one **laser plane** sweeping across the room.

A photodiode therefore sees two pulses per cycle, and the gap between them is what
carries the information:

```
one cycle, as seen by ONE photodiode

     sync flash                        laser plane crosses THIS diode
     (whole room, at once)             (a few µs of light)
         ┌────┐                                  ┌┐
 ────────┘    └──────────────────────────────────┘└──────────────►  t
         │                                       │
         │◄──────────────── dt ─────────────────►│
      t_sync                                 t_sweep

 dt is the angle.   angle_rad = (dt − 4000 µs) × 2π × 60 rev/s
                                      ▲
                     on-axis (0°) sweep arrives ≈ 4 ms after the sync

 the sync pulse WIDTH carries 3 bits:   code = skip·4 + data·2 + axis
    axis   which drum swept this cycle (they alternate)
    data   one bit of the OOTX frame (see below)
    skip   this base sits out this cycle, so two bases can share a room
```

Sweep a plane past a point and time it, and you have learned **one angle** to that point.
Do it with both drums and you have **two angles** — which together are a **ray** pointing
from the base station out into the room. You still do not know how far along that ray the
sensor is.

### From angles to a pose

That is what the **second base station** is for. Two bases each give a ray to the same
photodiode; the rays intersect, and the intersection is the diode's **3D position**. (In
practice the rays never meet exactly, so you take the closest point between them and use
the leftover gap as a quality measure — small gap, good measurement.)

One diode gives you position. To also get **orientation** you need several diodes at
*known* positions on the board: triangulate each one, then find the rigid rotation and
translation that best maps the known board layout onto the triangulated points. That is a
[Kabsch fit](https://en.wikipedia.org/wiki/Kabsch_algorithm), and it is what
`software/tracker_solver.py` does. Position from diodes, orientation from their pattern —
together, a **6-DoF pose**.

This only works if you know **where the base stations are**. That is the *survey*, and
measuring it is a separate job from tracking — see
[PC software](#pc-software-software).

### Why this is a good fit for a multi-agent testbed

This is the property that makes Lighthouse worth the effort, and it falls straight out of
the inversion above: **all the tracking work happens on the nodes, not in the
infrastructure.**

A base station is a dumb broadcaster. It sweeps light on a fixed schedule and has no idea
whether anything is listening — no return link, no association step, no per-agent state.
It behaves identically with one robot in the room or with fifty.

For a fleet of robots that buys you properties that are hard to get any other way:

- **Adding a robot costs one tracker board.** No extra base stations, no re-survey, no
  reconfiguration of anything already running. Room infrastructure is a fixed cost — two
  base stations — independent of fleet size.
- **No central bottleneck and no shared failure mode.** Each node computes its own pose
  from light it sees directly. Nothing solves N agents centrally, no bandwidth grows with
  the fleet, and a node that crashes or leaves is invisible to the others.
- **The loop can close on the robot.** Measurement, solve and controller all live on the
  agent; nothing has to round-trip through a host to close a control loop.
- **Occlusion is per-node and graceful.** A robot that loses line of sight degrades by
  itself. In a camera system, occlusion is a property of the *camera's* view, so one robot
  standing in the wrong place can degrade tracking for whatever is behind it.

Roughly how the usual options compare for a testbed this size:

| | Lighthouse | Camera mocap (Vicon / OptiTrack) | UWB (e.g. Qorvo) |
|---|---|---|---|
| Pose computed | **on each node** | on a central server | mixed; ranging needs a protocol |
| Cost of one more agent | one tracker board | more markers, possibly more cameras | one tag, plus radio airtime |
| Scales with fleet size | natively | server load and bandwidth grow | airtime is shared and finite |
| Agent → infrastructure link | **none** (receive only) | none, but the server sees all | yes, two-way ranging |
| Typical accuracy | millimetres | sub-millimetre | ~10 cm |
| Infrastructure cost | two base stations | many cameras + server | several anchors |

### What a node has to be told

Almost nothing — and that is the point. Two pieces of information, only one of which
anybody has to distribute:

1. **Where the base stations are**, in testbed coordinates — the *survey*. This is a
   property of the **room, not the robot**, so it is identical for every agent and **one
   UDP broadcast configures the whole fleet**. Moving a base station means re-surveying
   once and re-broadcasting once, not visiting every robot.
2. **Each base station's factory calibration** — and this one arrives *by itself*. Every
   base continuously transmits its own serial number and calibration constants over the
   air in the OOTX stream ([below](#ootx-the-base-station-tells-you-who-it-is)), so a node
   learns them from the light with nobody configuring anything.

So the only genuinely distributed state is a handful of numbers describing the room, sent
once to everyone at the same time. A node that boots late simply picks up the next
broadcast and joins.

> **Caveat in the current implementation.** The firmware applies only the `phase` term on
> chip and defers the full tilt/curve/gibbous correction to the PC, where it is read from
> a **hardcoded per-serial table** (`CALIB` in `tracker_solver.py`). That is a step away
> from the ideal above — it reintroduces per-installation state that OOTX was already
> delivering for free. Moving that correction back on chip would make each node fully
> self-contained apart from the survey. See [Known gaps](#known-gaps).

### OOTX: the base station tells you who it is

Each base also transmits a slow data stream by modulating **one bit into every sync
pulse** — the `data` bit above. Collect enough cycles and you recover a 33-byte
**OOTX frame**, CRC32-protected, containing the base's **serial number** and its
**factory calibration** (each drum is slightly imperfect: `phase`, `tilt`, `curve`,
`gibphase`, `gibmag`). At ~120 sync pulses per second a full frame takes a couple of
seconds to arrive.

Two things follow, and both matter in this repo:

- The serial is the **only reliable identity** a base has. Do not identify bases by which
  sync arrives first — a base seen *alone* is always "first", so the labels flip depending
  on which way the tracker faces.
- Without applying the factory calibration, angles are off by enough to wreck a pose.
  Getting a CRC-valid OOTX frame is the first real milestone when bringing a tracker up.

### V1 vs V2

This project is **V1 only**. V2 base stations replaced the sync flash with a single
rotor whose beam is modulated, so the timing scheme and the decoding are different. V1
hardware is cheap second-hand and much easier to decode, which is why it is used here.
Do not mix V1 and V2 base stations.

### Where to read more

| Link | Why it is worth your time |
|---|---|
| [nairol/LighthouseRedox](https://github.com/nairol/LighthouseRedox) | The reverse-engineering notes everyone else builds on. Start with [Light Emissions](https://github.com/nairol/LighthouseRedox/blob/master/docs/Light%20Emissions.md) and [Base Station](https://github.com/nairol/LighthouseRedox/blob/master/docs/Base%20Station.md) — the OOTX layout in our `base_station.h` comes from here. |
| [Trammell Hudson — Lighthouse](https://trmm.net/Lighthouse/) | Short, readable explainer with scope traces of the actual pulses. Good second read. |
| [ashtuchkin/vive-diy-position-sensor](https://github.com/ashtuchkin/vive-diy-position-sensor) | The best-documented DIY V1 sensor (Teensy). Its write-up explains the timing far better than most papers. |
| [cntools/libsurvive](https://github.com/cntools/libsurvive) | The serious open-source implementation — full solver, V1 + V2, calibration models. We use it as the survey backend, and our PC-side angle calibration follows its model. Also see its [wiki](https://github.com/cntools/libsurvive/wiki). |
| [HiveTracker](https://github.com/HiveTracker/firmware) ([site](https://hivetracker.github.io/)) | A tiny open-hardware Lighthouse tracker on nRF52 + TS4231. Architecturally the closest cousin to this project. |
| [cnlohr/esptracker](https://github.com/cnlohr/esptracker) | ESP-based tracker using the same TS4231 front end. |
| [guruthree/lighthouse1](https://github.com/guruthree/lighthouse1) | Focused specifically on V1 base station decoding. |
| [TheEpicDolphin/stm32-vive-position-sensor](https://github.com/TheEpicDolphin/stm32-vive-position-sensor) | Another STM32 take on the same problem. |
| [Triad Semiconductor TS4231](https://www.triadsemi.com/product/ts4231/) ([Arduino library](https://github.com/TriadSemi/TS4231)) | The receiver chip itself. Our bring-up handshake is a port of their reference library; the datasheet is in `material/datasheets/`. |

### The three things that will cost you a day each

Learn these now rather than by debugging:

1. **A TS4231 cannot be configured until it has seen light.** With no base powered, the
   config handshake simply never succeeds. Failures at startup are normal and the driver
   retries — see the protocol notes under [Firmware](#firmware).
2. **The bases must be optically synced** (they must see each other) or cable-synced. Two
   bases both set to mode `A` will not decode. Use modes `b` and `c`.
3. **Sign and axis conventions are where the time goes.** Every stage — the sweep angle's
   sign, which way a base's optical axis points, which base is "A" — is a convention that
   two pieces of code can disagree about while both look correct. This is exactly where
   this project is currently stuck; see [Known gaps](#known-gaps).

---

## How this project works

Pose solving happens **on the PC**, libsurvive/hivetracker style. The tracker only
decodes and streams angles — that is a deliberate change from an earlier on-chip PnP
solver, which diverged because the photodiodes are coplanar (see
[Coplanarity](#coplanarity-the-one-real-design-limitation)). Everything up to and including
the bearings works; the PC solve at the end of this chain is the part that is still wrong.

```
Lighthouse V1 base stations (2×, optically synced)
        │  IR sync flash + rotating laser sweep, 60 Hz
        ▼
TS4231 ×5  ──E (envelope)──►  STM32F411  ── decode ─────────────┐
BPW34S photodiodes                        pulse pairing,        │
                                          sync/sweep classify,  │
                                          OOTX + factory cal,   │
                                          calibrated bearings   │
                                                                │ UART 921600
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
                                          {skip, data, axis} bits against a TRACKED width
                                          lattice, cross-checks skip/axis per cycle,
                                          times sweeps at the pulse CENTER, labels each
                                          sweep master/slave (2 syncs) or solo (1 sync)
        │ OOTX bits per channel      │ dt per (slot, axis) + role
        ▼                            ▼
firmware/tracking/base_tracker.{h,cpp}   identity + calibration across ALL sensors:
  3 OOTX streams per sensor (master/slave/solo) → ootx_decoder (CRC32) → base_station
  (per-rotor factory calibration, stored by SERIAL); role A = master, B = slave; solo
  sweeps attributed via that sensor's own OOTX serial, otherwise dropped
        ▼
firmware/tracking/sweep_assembler.{h,cpp} groups the accepted sweeps of one V1 cycle
  (one base, one rotor, all diodes) into one block for MsgSweep; TIM5 times mapped to TIM2
        ▼
firmware/firmware.cpp                     owns 5 sensors + BaseTracker + SweepAssembler;
                                          streams MsgSweep per cycle (~120 Hz), MsgAngles
                                          ~20 Hz, MsgBaseCal (new base + every 2 s),
                                          MsgStatus 1 Hz;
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
| `BaseCal` 0x13 | →host | `MsgBaseCal` | `<IHBB10f` | one base's OOTX factory calibration (serial, fw, mode, role, phase/tilt/curve/gibphase/gibmag × 2 rotors); ESP32 forwards it as JSON `vive-tracker-basecal/1` on UDP :8052 | yes |
| `Sweep` 0x14 | →host | `MsgSweep` | `<IIBBBB5I5HH` | one V1 cycle: sync time of the sweeping base (TIM2 ticks, 10 ns), base serial, role, axis, `valid` mask, flags, **raw** `dt` (sweep centre − own sync, ticks) and pulse width (0.1 µs) per diode, `seq`. Hit time = `t_sync + dt`; angle = `(dt − 400000)·2π·60/1e8` before calibration. ESP32 forwards the raw frame on UDP :8054 | yes |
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
- **Do not decode sync widths against a fixed reference.** Nominal lengths
  `62.5 + code·10.417 µs` are *maxima* (nairol); the real pulse lies in the 10.4 µs window
  below, and the width seen through a TS4231 also shifts with distance/incidence (and may be
  stretched). Rounding around a fixed value is up to half a step wrong, which flips the
  **axis** bit (for some codes skip/data too) for every pulse in half of each window — while
  OOTX can still pass CRC at bench distance. `LighthouseSensor` tracks the width lattice
  phase continuously and resolves the code-0 step index from evidence (codes outside 0..7;
  single-sync cycles with a sweep must be skip=0). Sweeps are dropped when the cycle fails a
  cross-check (skips equal in a 2-sync cycle; same axis in consecutive sweeping cycles).
- **Time the sweep at the pulse center** (`start + width/2`), not the rising edge: the laser
  plane has finite thickness, so the edge is early by width/2 (10–30 µs pulses → 6–17 mm at
  3 m), and the width varies with pose so calibration cannot absorb it.
- Two synced bases (modes `b`/`c`) emit sync A then sync B ~400 µs apart. Both must be
  optically synced or sync-cabled; two bases both in mode `A` will not decode.
- **Base identity is per sensor.** Sync *slots* are per sensor: a sensor that sees only the
  slave calls it slot 0 — the index another sensor uses for the master. One global slot→base
  table therefore files that sensor's sweeps (and calibration) under the wrong base.
  `BaseTracker` resolves it per sensor: in a 2-sync cycle slot 0 = master = **A**, slot 1 =
  slave = **B** (TDM order, certain); in a 1-sync cycle the sensor decodes that base's own
  OOTX stream and uses its serial (a ~400 µs sync phase jump restarts that identity).
  Unidentified solo sweeps are dropped, never guessed. OOTX is decoded on every sensor.
- **One faulty sensor must not flip A/B.** A CRC-valid frame proves the *bits*, not the
  master/slave *order* a sensor assigned them (a spurious pulse can reorder a cycle).
  `BaseTracker` therefore (a) treats paired frames as **votes** — a role is set after 2 and
  replaced only after 3 net votes; (b) keeps a **phase reference per timer** (TIM2 sensors,
  TIM5 sensor) from paired cycles: master sync time + master→slave offset. A sensor whose
  cycles contradict it is untrusted (no votes, paired sweeps dropped; status `tr=0`,
  `vRej`, `phMis`). Sensors seeing a single base get their identity **from timing
  immediately**, instead of waiting 3–6 s for that base's OOTX frame.
- **Light and dark alternate.** Classifying inter-edge intervals by duration alone turns a
  short *dark* gap (< 200 µs, e.g. a spurious second flash) into a phantom sync. After a
  pulse-length interval the next short interval is treated as dark; every long gap resyncs.
- The sweep belongs to the base whose sync had `skip == 0`; the angle is proportional to
  `sweep_center − that base's sync_t`, and must fall in the 1000–7000 µs window.
- **The 33-byte OOTX payload is interleaved per field**, not array-of-structs: `fcal_0_x`
  then `fcal_1_x` for phase(6/8), tilt(10/12), curve(16/18), gibphase(23/25), gibmag(27/29);
  unlock@14, hw@15, accel@20-22, mode@31, faults@32. CRC32 poly 0xEDB88320; floats are
  IEEE-754 half precision. Protocol v4/v5 blocks are 31 bytes (no mode/faults) and are
  accepted.
- Nominal angle: 60 Hz rotor, on-axis sweep ≈ 4000 µs after sync →
  `angle_rad = (dt_ticks − 400000) · 2π·60/100e6`, minus the per-rotor `phase`. The firmware
  applies phase only; the **full tilt/curve/gibbous correction is applied on the PC**, where
  it is testable (`software/tracker_solver.py`). The PC takes the calibration values from
  `MsgBaseCal` (live OOTX); the `CALIB` table there is only a fallback.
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

It does five things:

1. **UART bridge.** `Serial1` on RX = IO6, TX = IO5 @ 921600 (matching the v1 board traces;
   must equal `huart1` on the STM32).
   Parses the frame protocol, decodes `Status`/`Angles`/`Sample` and prints them, and
   forwards USB bytes straight back to the STM32 so a PC can inject config frames.
2. **Survey receiver.** Joins WiFi (STA; `WIFI_SSID`/`WIFI_PASS` at the top of the `.ino`),
   listens on **UDP :8051** for the PC's `vive-lighthouse-survey/1` JSON and relays it to the
   STM32 as `SetWorldA(0x21)` and `SetBaseB(0x20)`. Re-sending every datagram is harmless and
   configures an STM32 that booted late.
3. **Angle forwarder.** Repackages each `MsgAngles` as `vive-tracker-angles/1` JSON and sends
   it (≤50 Hz) to **UDP :8052** on whoever last published the survey — this is what feeds the
   PC solver.
4. **Binary forwarder.** `MsgSweep`, `MsgBaseCal` and `MsgStatus` frames are copied unchanged
   (whole frames, several per datagram, ~every 10 ms) to **UDP :8054** — the input of
   `software/sweep_logger.py`. Sent to whoever last sent a datagram to :8051 (the survey, or
   the logger's `--esp` hello), otherwise broadcast.
5. **Dashboard** at `http://tracker.local/` (mDNS) or `http://<esp-ip>/`, on the built-in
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
| `tracker_solver.py` | **The solver — currently the broken link.** Hears the survey (:8051) and the bearings (:8052), triangulates each diode from the two bases, Kabsch-fits the known sensor cross → full pose, serves a live 3D view on :8556, optionally broadcasts `vive-tracker-pose/1`. Runs, but the pose is not yet trustworthy — see [Known gaps](#known-gaps). |
| `core.py` | Shared geometry, config loading, network payload format (pure numpy). |
| `sources.py` | The two backends behind one interface (`OpenVRSource` / `LibsurviveSource`). |
| `discover.py` | List devices and ids. **Run this first.** |
| `survey.py` / `stream.py` | Headless one-shot survey / continuous UDP publisher. |
| `visualize.py` | Quick matplotlib top-down sanity plot. |
| `solve_from_angles.py` | Debug: triangulate from streamed angles, search the angle convention, print positions. |
| `sweep_logger.py` | Records the per-cycle `MsgSweep` stream (UDP :8054): raw frames (`.bin`, replayable), one CSV row per diode hit (hit time, raw dt, width, raw + phase-corrected angle), OOTX calibration (`_basecal.json`); prints blocks/s per base+axis and `seq` gaps. |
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
| 8054 | ESP32 → PC | binary frames | `MsgSweep` / `MsgBaseCal` / `MsgStatus` exactly as on the UART (see wire protocol) |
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
   Steps 1–4 are known to work; **step 5 is where it currently falls over** — you will get a
   pose, but do not trust it. See [Known gaps](#known-gaps).

Steps 1–4 are also the right diagnostic ladder: each one has an unambiguous pass/fail signal
(heartbeat, `BASE A id=…`, survey-fresh, RGB green), so if something is wrong you can tell
*how far* the chain got before reaching the part that is still broken.

---

## Known gaps

### The open problem: pose estimation is wrong

Bearings arrive and the solver runs, but the pose it produces is not correct or stable
enough to use. **This is the thing to work on.** Everything upstream of it is verified —
OOTX frames pass CRC32, so the pulse decode and the axis/data/skip bit assignment are
sound — which puts the fault in one of the convention or survey stages below. They are
listed roughly in the order worth checking, and they are not mutually exclusive.

1. **Angle→ray convention.** `tracker_solver.py` searches 16 sign/swap conventions
   (`CONVS`) and keeps the one whose two rays come closest to meeting. A pure
   smallest-gap search **can lock onto a mirror solution** at some geometries, and a wrong
   lock looks plausible — small residual, wrong place. `LOCK_CONV` is currently hardcoded
   to `((-1,-1,-1,False), "B-A")` from an earlier run. Re-derive it: put the tracker on a
   known testbed point, set `LOCK_REF_POS` to that point, and let it pick the convention
   that lands there rather than the one with the smallest gap.
2. **Base-station survey.** The whole solve is rigid to the base poses. If
   `tracker_mount_in_testbed` in `config.json` or the libsurvive lighthouse cache is
   stale — in particular if a base was **physically moved** without a forced recalibrate —
   every pose is wrong in a way that looks like a solver bug. Re-run the calibration app
   and force a libsurvive recalibrate before blaming the maths.
3. **Base axis convention.** The firmware models a base as looking down **+Z**;
   libsurvive's lighthouse frame looks down **−Z**. `network.base_axis_fix_quat` in
   `viz_config.yaml` exists to bridge this and is currently **identity** — with a comment
   saying the PC solver handles it instead. Confirm that is actually true end to end, and
   that the fix is not being applied twice or not at all.
4. **A/B correspondence.** `SetWorldA` must carry the pose of the base the firmware calls
   A (= the TDM master, mode `b`). The firmware reports `baseA_id` in `Status`; the host picks
   A/B by `base_A_name` / `base_B_name` in `config.json`. If those disagree, the two rays are
   swapped and the intersection is meaningless. One-time static check. (The *per-sensor*
   A/B mix-up for diodes that see only one base is fixed in the firmware, see protocol notes.)
5. **Body-frame yaw, 90°.** See the next item — this one biases orientation rather than
   position, so it will not explain a bad position fix, but it will corrupt the Kabsch
   orientation.
6. **Gen-1 angle calibration.** The calibration values now come from the base stations
   themselves (`MsgBaseCal` → `vive-tracker-basecal/1` → `update_calibration`); the hardcoded
   `CALIB` table is only a fallback. `MEAS_SIGN` is still a guess that flips the sweep-angle
   sign — verify it.
7. **Decoder fixes are simulation-verified only.** Sync-width lattice tracking, sweep-center
   timing, per-sensor identity and OOTX-on-all-sensors pass `firmware/host_test` but have not
   run on the board yet. First bring-up check: `dec S*` status lines — `c0` (tracked code-0
   window center, ~52–68 µs expected), `lk=11` (locked), `bad` (cross-check failures should
   stay near 0), and `ootx: ok` rising on all watching sensors.

A useful bisection: `software/solve_from_angles.py` triangulates from the same streams but
prints the per-diode breakdown and the convention search, so you can see *which* stage goes
wrong rather than only that the final pose is bad.

### Other gaps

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
- **Host regression test.** `make -C firmware/host_test` synthesizes V1 emissions (width
  offsets −14…+8 µs, drift, noise, single-base sensors, a single-base room, an injected
  faulty sensor with a missing master sync + spurious second sync) and checks the decode
  chain end to end, including role stability (no A/B flips). It is outside the CubeIDE project on purpose (it has a `main()`).
- **The sensor arrays are coplanar.** See
  [above](#coplanarity-the-one-real-design-limitation). This is why the on-chip PnP was
  abandoned, and it is why orientation is the weakest part of the current fit even once the
  position is right — the next board revision should break the plane.

---

## TODO

### Stream measurements per sweep (`MsgSweep`) instead of only snapshots

**Why.** `MsgAngles` is a snapshot every 50 ms: the latest angle per diode × base × axis that is
younger than 250 ms, with one timestamp for the whole message. That has three consequences:

- **Mixed measurement times.** With two bases each base+axis is only updated every 33 ms
  (cycle 0: A axis 0, 1: A axis 1, 2: B axis 0, 3: B axis 1). One `MsgAngles` combines angles up
  to ~25 ms apart (up to 250 ms when stale), yet the solver triangulates them as simultaneous.
  At 0.5 m/s, 25 ms is already ~12 mm.
- **Data thrown away.** 120 sweeps/s arrive, 20 snapshots/s leave — ~5 of 6 measurements are
  overwritten.
- **No basis for IMU fusion.** Without a timestamp per measurement, sweeps cannot be fed to a
  Kalman filter one at a time or aligned with IMU samples.

**What.** One V1 cycle = one base station, one rotor, one sweep over all diodes — the same shape as
a Lighthouse V2 sweep block in the Crazyflie firmware (one base, one plane, all diodes).
**Implemented** as `MsgSweep` (0x14, see the wire-protocol table). Differences to the first draft:
raw `dt` ticks instead of float angles (the host applies the full OOTX calibration and gets each
diode's hit time `t_sync + dt` for free), `t_sync` in TIM2 ticks instead of µs, plus a `seq`
counter. 44 B payload.

**Benefits.**
- Every measurement at its real time → per-sweep Kalman update, IMU time alignment.
- All 120 sweeps/s instead of 20 snapshots/s.
- Timing policy (which sweeps to combine, motion compensation) moves to the PC, where it is testable.
- Raw recordings for offline evaluation / datasets.
- Pulse width per diode for reflection rejection (and possibly a distance hint).
- Same shape as a V2 measurement (base + plane + per-diode angle + time) → PC side survives a V2 switch.

**Costs / pitfalls.**
- [x] **UART bandwidth.** 44 B + 6 B framing = 50 B × 120 Hz = 60 kbit/s — more than half of
  115 200 baud before text logs. Raised to **921 600 baud** (`huart1` in `tracker_stm32.ioc` +
  `MX_USART1_UART_Init`, `LINK_BAUD` in `esp32/src/main.cpp`; both must match).
- [x] **Block assembly.** `tracking/sweep_assembler` groups by role, axis and sync time (±1 ms),
  closes a block 10 ms after its sync, drops sweeps of an already closed cycle as late. Sensor 4
  (TIM5) is mapped to TIM2 time with an offset measured every main-loop pass; both counters run
  freely (`TS4231::stopCapture` no longer lets HAL stop them). Covered by `firmware/host_test`
  (TIM5 offset incl. 32-bit wrap, sensor 4 delivered one cycle late; every block checked).
- [x] **Clock for IMU fusion.** `t_sync` is STM32 TIM2 time; a future IMU must be timestamped
  with `TIM2->CNT` (e.g. in its data-ready interrupt).
- [x] **Protocol change in all three places** (`messages.h`, `esp32/src/main.cpp`,
  `software/sweep_logger.py`). `MsgAngles` is unchanged. Forwarded as raw binary frames on
  UDP :8054 instead of JSON (exact values, little ESP32 CPU, scales to a later IMU stream).
- [ ] **Coordinate** with the IdeenExpo use: the dashboard / LED logic depends on the current
  messages (unchanged), but the **baud rate changed** — STM32 and ESP32 must be flashed together.

**Suggested order.**
1. [x] Verify the reworked decoder (`firmware/host_test`) on hardware first — otherwise two changes
   get debugged at once.
2. [x] Add `MsgSweep` next to `MsgAngles`, raise the baud rate, extend `firmware/host_test` with a
   block-assembly scenario.
3. [x] PC logger that records sweeps (`software/sweep_logger.py`).
4. [ ] Verify on hardware: ~120 blocks/s with two bases, no `seq` gaps, `txdrop`/`bindrop` 0,
   angles from `MsgSweep` agree with `MsgAngles` at rest (status line `sweep: sent= late= ovf=`).
5. [ ] First datasets (static noise per diode, pulse widths vs. distance).
6. [ ] Kalman filter / IMU fusion on per-sweep measurements.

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
