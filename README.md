# HLK-LD245X

[![PlatformIO Registry](https://badges.registry.platformio.org/packages/fiooodooor/library/HLK-LD245X.svg)](https://registry.platformio.org/libraries/fiooodooor/HLK-LD245X)
[![GitHub release](https://img.shields.io/github/v/release/Fiooodooor/HLK-LD245X)](https://github.com/Fiooodooor/HLK-LD245X/releases/latest)
[![BSD 3-Clause](https://img.shields.io/badge/license-BSD%203--Clause-blue.svg)](https://github.com/Fiooodooor/HLK-LD245X/blob/main/LICENSE)

Read Hi-Link radar reports over UART with Arduino or PlatformIO. Track people with **LD2450**, monitor passing vehicles with **LD2451**, or detect presence with **LD2420** (experimental).

## Quick start

**Using PlatformIO?** Open one of these complete ESP32 projects. Each includes `platformio.ini`, `src/main.cpp`, wiring instructions and sample output.

- [LD2450 · Track people](https://github.com/Fiooodooor/HLK-LD245X/tree/main/extras/platformio/LD2450) — position, distance, bearing and radial speed for up to three targets.
- [LD2451 · Monitor vehicles](https://github.com/Fiooodooor/HLK-LD245X/tree/main/extras/platformio/LD2451) — count vehicles, find the nearest approaching one and check the radar's alarm.
- [LD2420 · Detect presence](https://github.com/Fiooodooor/HLK-LD245X/tree/main/extras/platformio/LD2420) — read presence and range, plus all 16 gate readings when energy mode is active.

**Using Arduino IDE?** Install **HLK-LD245X** in Library Manager, select your board and open **File → Examples → HLK-LD245X**. Choose the [LD2450](https://github.com/Fiooodooor/HLK-LD245X/blob/main/examples/LD2450/LD2450.ino), [LD2451](https://github.com/Fiooodooor/HLK-LD245X/blob/main/examples/LD2451/LD2451.ino) or [LD2420](https://github.com/Fiooodooor/HLK-LD245X/blob/main/examples/LD2420/LD2420.ino) sketch.

**No sensor yet?** [Download the repository](https://github.com/Fiooodooor/HLK-LD245X/archive/refs/heads/main.zip), extract it and run `python tools/radar_viewer/viewer.py --demo` from its root with Python 3.10+ and Tk.

## PlatformIO

PlatformIO manages the board toolchain, Arduino framework and library dependencies. Install [PlatformIO IDE for VS Code](https://platformio.org/install/ide?install=vscode) or [PlatformIO Core](https://platformio.org/install/cli).

Open the example folder containing `platformio.ini`. For an existing PlatformIO project using the Arduino framework, add the library to the board environment. If you already have a `lib_deps` list, append the package to it.

```ini
lib_deps = fiooodooor/HLK-LD245X@^1.0.2
```

See the [PlatformIO guide](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/platformio.md) for the full ESP32 configuration, wiring, upload commands and sample output.

## Arduino setup

Use a hardware UART for the radar and a separate port for logs. The standard LD2450 sketch requests multi-target mode at startup. To keep your current mode, use the [read-only example below](#read-only-arduino-example).

1. With power off, check the module's supply, UART logic levels and [pin assignments](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/setup.md#wiring) for your board. On a classic ESP32 Dev Module the examples use GPIO16/17 (RX/TX) for LD2450 and LD2420 or GPIO26/27 for LD2451.
2. Connect **radar TX → board RX**, **radar RX ← board TX** and **GND ↔ GND**. The second wire lets the sketch send configuration commands.
3. Upload the matching sketch and open **Serial Monitor at 115200 baud**. The radar UART uses the model's baud rate below.

### Radar baud rates and units

- **LD2450** uses 256000 baud. Position and range are in mm, radial speed in cm/s.
- **LD2451** uses 115200 baud. Range is in m and speed in km/h. The driver caches five vehicles. Use `onTarget()` for every reported record.
- **LD2420** uses 115200 baud in the examples. Some firmware needs 256000. Range is in cm and can arrive after the initial presence report.

For other boards, Arduino CLI and manual installs, see [Arduino setup](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/setup.md).

## Read-only Arduino example

On an Arduino Mega 2560, connect LD2450 TX to RX1 (19) and share ground. Leave radar RX disconnected. Upload this sketch and move in front of the radar. Each valid target produces one line in Serial Monitor.

```cpp
#include <Arduino.h>
#include <HLK-LD245X.h>
using namespace esphome::ld245x;

LD2450 radar;

void setup() {
  Serial.begin(115200);
  Serial1.begin(LD2450_SERIAL_SPEED);
  radar.begin(Serial1, false);
}

void loop() {
  if (!radar.update()) return;
  for (uint8_t i = 0; i < radar.getSensorSupportedTargetCount(); ++i) {
    const auto target = radar.getTarget(i);
    if (target.isValid()) Serial.println(target.format());
  }
}
```

For example, a target 3 m to the left and 4 m ahead might produce this line.

```text
T:0:x=-3000:y=+4000:v=-125:d=5000:l=-37:valid=1
```

Here `d=5000` means 5 m away, `l=-37` means 37° left of centre and `v=-125` is radial speed in cm/s. A successful `update()` can report zero targets. Check `isValid()` on each slot because valid slots can have gaps.

## Documentation

- [Arduino output and JSON](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/reading.md) and [empty reports vs. timeouts](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/debugging.md#check-for-fresh-reports)
- [Report diagrams and charts](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/reports.md), [configuration sessions](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/configuration.md) and [UART commands](https://github.com/Fiooodooor/HLK-LD245X/blob/main/PROTOCOLS.md)
- [Python Radar Viewer](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/radar-viewer.md) for Windows and Linux, including live plots, LD2420 settings, noise scans and CSV replay
- [Raspberry Pi](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/raspberry-pi.md) for a headless Linux reader or Pico sketches

## Troubleshooting

- **No targets appear.** Check the sensor baud, shared ground and RX pin. The tracking sketches only print valid slots.
- **Unreadable text.** Set the console to 115200 baud and verify the radar port separately.
- **Port busy.** Close Serial Monitor before opening the same port in the viewer or uploading a sketch.

## Contributing

See the [build and test guide](https://github.com/Fiooodooor/HLK-LD245X/blob/main/test/README.md). For decoder changes, include a sample report or a regression test. Follow the [security policy](https://github.com/Fiooodooor/HLK-LD245X/blob/main/SECURITY.md) for private vulnerability reports.

## License

Developed by [Fiooodooor](https://github.com/Fiooodooor) using Hi-Link protocol documentation. Released under the [BSD 3-Clause license](https://github.com/Fiooodooor/HLK-LD245X/blob/main/LICENSE).

[Documentation index](https://github.com/Fiooodooor/HLK-LD245X/tree/main/docs) · [Release notes](https://github.com/Fiooodooor/HLK-LD245X/blob/main/CHANGELOG.md)
