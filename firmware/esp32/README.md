# ESP32 tracker bridge — PlatformIO

Open this directory (`firmware/esp32`) in VS Code and install the recommended
**PlatformIO IDE** extension. Let PlatformIO install the toolchain and ArduinoJson,
then use **PlatformIO: Build**, **PlatformIO: Upload**, and
**PlatformIO: Serial Monitor** from the command palette.

The firmware is in `src/main.cpp`, moved from `tracker_esp32/tracker_esp32.ino`
with an explicit `Arduino.h` include. Its behavior and existing settings are
preserved. Edit `WIFI_SSID` and `WIFI_PASS` near the top for your network.

From a PlatformIO terminal in this directory:

```sh
pio run
pio run --target upload
pio device monitor
```

The target is the custom tracker's **ESP32-S3-WROOM-1**, using the
`esp32-s3-devkitc-1` board definition with conservative **4 MB flash**, DIO mode,
and **no PSRAM**. The module's exact memory suffix is not documented in the repo;
check its marking before changing these settings. Larger flash modules can use
this configuration without using their extra capacity.

Native USB serial is enabled for the board's USB connector. The STM32 link stays
on RX GPIO6 / TX GPIO5 at 115200 baud; the RGB LED stays on GPIO12.
The serial monitor also runs at 115200 baud.

Upload and monitor ports are detected automatically. If multiple devices are
connected, add `upload_port` and `monitor_port` to `platformio.ini` (for example,
`/dev/ttyACM0` on Linux). If the first upload cannot connect, hold BOOT, press and
release RESET, release BOOT, and retry. On a custom board these correspond to
holding GPIO0 low during reset.

After connecting to WiFi, the dashboard is available at `http://tracker.local/`
or the IP address printed in the serial monitor.

Platform and library versions are pinned for reproducible builds. WiFi, UDP,
WebServer, mDNS, and the RGB LED API are provided by the Arduino ESP32 framework.

Reference: [PlatformIO ESP32-S3 board definition](https://docs.platformio.org/en/latest/boards/espressif32/esp32-s3-devkitc-1.html).
