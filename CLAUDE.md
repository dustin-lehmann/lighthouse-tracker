# CLAUDE.md

Guidance for Claude Code (claude.ai/code) when working in this repository.

## What this is

A SteamVR / HTC Vive **Lighthouse V1** positional tracker: custom KiCad boards with
TS4231 optical receivers, STM32 firmware that decodes sweep timing into calibrated
bearings, an ESP32 WiFi bridge, and PC tools that survey the room and solve the pose.

**Read `README.md` first** — it carries the full hardware description (board-by-board,
pin maps, sensor geometry), the firmware architecture, the wire protocol, the
Lighthouse V1 protocol gotchas, build instructions, and the known gaps. This file
only adds what a reader of the README still needs in order to *change* things safely.

```
electronics/  4 KiCad 10 projects; bilbo_lighthouse_tracker_v1 is the firmware target
firmware/tracker_stm32/       STM32CubeIDE project — the tracker
firmware/esp32/tracker_esp32/ Arduino sketch — UART bridge, WiFi, dashboard
software/                     PC survey + calibration + solver (Python)
material/datasheets/          TS4231 and Vive datasheets
```

## Current state

The decode chain works and is CRC-verified; **the pose estimation does not**.
`software/tracker_solver.py` runs and emits a pose, but it is not correct or stable. Treat
any pose number from this system as untrustworthy until that is fixed. The suspects (angle
convention lock, stale survey, base axis convention, A/B correspondence, 90° body-frame
yaw, hardcoded per-serial `CALIB`) are enumerated under "Known gaps" in `README.md` — read
that before touching the solver, and do not "fix" the firmware decode to chase a symptom
that lives downstream of it.

The decode layer was reworked after a protocol review found real defects in it (sync width
decoded against a fixed reference → axis/skip flips depending on pulse width; sweep timed at
the rising edge; per-sensor sync slots mapped through one global base table; OOTX only from
sensor 0; calibration hardcoded on the PC). Those fixes are covered by
`firmware/host_test` (run `make -C firmware/host_test` after touching `tracking/`) but are
**not yet verified on hardware**.

## The one architectural fact to hold onto

**Pose solving happens on the PC, not on the tracker.** The STM32 decodes and streams
calibrated per-diode bearings (`MsgAngles`); `software/tracker_solver.py` triangulates
and fits. An earlier on-chip Levenberg-Marquardt PnP was removed because the photodiode
array is coplanar and the solve diverged.

Consequences that repeatedly mislead people:

- `firmware/tracking/tracker_pose.{h,cpp}` and `pose_math.h` are **dead code**, kept for
  reference. Nothing includes them.
- `MsgSample` (0x10) is **never emitted**, though the ESP32 still decodes it.
- `SetBaseB` (0x20) and `SetWorldA` (0x21) arrive and get parsed, but `firmware.cpp`
  never calls `setMessageHandler`, so they are **dropped**. The ESP32 still relays them.

Do not "fix" a symptom that traces back to one of these without deciding first whether
the dead path should be removed or revived.

## Editing rules

- **CubeMX owns `Core/` and `Drivers/`.** Only edit inside `USER CODE` markers there.
  All new logic goes under `firmware/tracker_stm32/firmware/`. Change pins or
  peripherals via `tracker_stm32.ioc` and regenerate — that preserves `USER CODE` blocks
  and the `firmware/` tree.
- After adding a **new `.cpp`**, refresh the CubeIDE project (F5) before building, or the
  per-folder `subdir.mk` is not regenerated and you get undefined-reference link errors.
- This project was **hand-converted from IAR EWARM to CubeIDE**. Several settings CubeMX
  would normally supply were added manually — see the "Build and flash" section of
  `README.md` before touching build configuration.
- `printf` is newlib-nano: **no `%f`**. Text logs use scaled integers deliberately.
- `firmware/communication/messages.h` is the **single source of truth** for the wire
  protocol. `tracker_esp32.ino` mirrors those structs and the CRC8 by hand, and the
  Python hosts follow the `struct` format strings in its comments — change one, change
  all three.
- The STM32 and ESP32 targets are otherwise decoupled: different toolchains, no shared
  source.
- `tracking/lighthouse_sensor`, `ootx_decoder`, `base_station`, `base_tracker` and
  `sweep_assembler` are HAL-free on purpose so the host test can compile them. Keep HAL calls
  in `firmware.cpp`.
- The STM32↔ESP32 link runs at **921 600 baud** (`huart1` / `LINK_BAUD`); change both or nothing
  gets through. `MsgSweep` (0x14) is the per-cycle raw stream; the ESP32 forwards it unchanged
  on UDP :8054 (`software/sweep_logger.py`).
- `tracking/base_tracker.cpp` is a newer file: if CubeIDE reports undefined references to
  `BaseTracker`, refresh the project (F5).
- The firmware pin map is **v1-board specific** and hardcoded in `firmware.cpp`. The
  `_top` board uses different pins (README has both tables).

## Workspace conventions

- Part of a Seafile-synced workspace (`/Users/lehmann/work` → `/Users/lehmann/Seafile/work`).
  Always use absolute paths.
- KiCad writes `.history/` snapshots and `*-backups/` archives that grow to hundreds of
  megabytes. Both are gitignored; do not commit them.
- `software/config.json` holds the measured room calibration and **is** tracked;
  `survey_result.json` is generated output and is not.
