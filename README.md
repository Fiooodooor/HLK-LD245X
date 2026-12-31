# <img src="https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/18414a7b4744f975ff9a6af3209f77d627684bba/docs/assets/hlk-ld245x.png" alt="HLK-LD245X" width="360">

[![PlatformIO Registry](https://badges.registry.platformio.org/packages/fiooodooor/library/HLK-LD245X.svg)](https://registry.platformio.org/libraries/fiooodooor/HLK-LD245X)
[![GitHub release](https://img.shields.io/github/v/release/Fiooodooor/HLK-LD245X)](https://github.com/Fiooodooor/HLK-LD245X/releases/latest)
[![BSD 3-Clause](https://img.shields.io/badge/license-BSD%203--Clause-blue.svg)](https://github.com/Fiooodooor/HLK-LD245X/blob/main/LICENSE)

Read Hi-Link radar reports over UART with Arduino or PlatformIO. Track people with **LD2450**, monitor passing vehicles with **LD2451**, or detect presence with **LD2420** (experimental).

[Visual guide](https://github.com/Fiooodooor/HLK-LD245X/tree/main/docs) · [Decode radar reports](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/reports.md) · [Configuration and ACKs](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/configuration.md)

## Quick start

**Using PlatformIO?** Open one of these complete ESP32 projects. Each includes `platformio.ini`, `src/main.cpp`, wiring instructions and sample output.

- [LD2450 · Track people](https://github.com/Fiooodooor/HLK-LD245X/tree/main/extras/platformio/LD2450) — position, distance, bearing and radial speed for up to three targets.
- [LD2451 · Monitor vehicles](https://github.com/Fiooodooor/HLK-LD245X/tree/main/extras/platformio/LD2451) — count vehicles, find the nearest approaching one and check the radar's alarm.
- [LD2420 · Detect presence](https://github.com/Fiooodooor/HLK-LD245X/tree/main/extras/platformio/LD2420) — read presence and range, plus all 16 gate readings when energy mode is active.

**Using Arduino IDE?** Install **HLK-LD245X** in Library Manager, select your board and open **File → Examples → HLK-LD245X**. Choose the [LD2450](https://github.com/Fiooodooor/HLK-LD245X/blob/main/examples/LD2450/LD2450.ino), [LD2451](https://github.com/Fiooodooor/HLK-LD245X/blob/main/examples/LD2451/LD2451.ino) or [LD2420](https://github.com/Fiooodooor/HLK-LD245X/blob/main/examples/LD2420/LD2420.ino) sketch.

**No sensor yet?** [Download the repository](https://github.com/Fiooodooor/HLK-LD245X/archive/refs/heads/main.zip), extract it and run `python tools/radar_viewer/viewer.py --demo` from its root with Python 3.10+ and Tk.

## PlatformIO

PlatformIO manages the board toolchain, Arduino framework and library dependencies. Install [PlatformIO IDE for VS Code](https://platformio.org/install/ide?install=vscode) or [PlatformIO Core](https://platformio.org/install/cli).

### Run a project on ESP32

1. Download the matching example from the [registry](https://registry.platformio.org/libraries/fiooodooor/HLK-LD245X) or open its folder under `extras/platformio` in the repository. Open the directory containing `platformio.ini`.
2. With power off, connect radar TX to **GPIO16** for LD2450 or LD2420, or **GPIO26** for LD2451. Share ground and check the sensor's supply and UART logic levels. The PlatformIO examples only receive data, so radar RX can stay disconnected.
3. Connect the ESP32 over USB. Use **Build**, **Upload** and **Monitor** in PlatformIO IDE, or run the following in the project directory.

```sh
pio run
pio run -t upload
pio device monitor
```

The first build installs the dependencies. All three projects print to the USB monitor at **115200 baud**. The radar runs on a separate port, `Serial1`. Adjust `radarRx`, `radarTx` and `radarBaud` in `src/main.cpp` to match your board and firmware.

For example, one LD2450 report might look like this.

```text
Slot 0 | x=-3000 mm y=4000 mm | range=5000 mm | -37 deg | -125 cm/s
```

### Add the library to an existing project

Add `fiooodooor/HLK-LD245X@^1.0.2` to your environment's `lib_deps`. Here is a complete configuration for a classic ESP32 Dev Module.

```ini
[env:esp32dev]
platform = espressif32@6.12.0
board = esp32dev
framework = arduino
monitor_speed = 115200
lib_deps = fiooodooor/HLK-LD245X@^1.0.2
```

Include `<Arduino.h>` and `<HLK-LD245X.h>` in `src/main.cpp`. Use `@1.0.2` for an exact version pin. To install from Git, use `https://github.com/Fiooodooor/HLK-LD245X.git#1.0.2` as the dependency.

## Installation

### Arduino IDE and CLI

Search for **HLK-LD245X** by Miłosz Linkiewicz in Arduino Library Manager, or install it using Arduino CLI.

```sh
arduino-cli lib update-index
arduino-cli lib install "HLK-LD245X@1.0.2"
```

For manual installation, download `HLK-LD245X-1.0.2.zip` from the [release](https://github.com/Fiooodooor/HLK-LD245X/releases/tag/1.0.2) and select **Sketch → Include Library → Add .ZIP Library**. The Arduino drivers have no external library dependencies.

## Hardware compatibility

Use a free hardware UART. For configuration commands, connect sensor RX to the board's TX as well as sensor TX to RX. Check your module's voltage requirements. Keep debug output on a separate port.

- **Arduino Mega** — radar on `Serial1`, monitor on `Serial`.
- **ESP32 Dev Module** — RX/TX on GPIO16/17 for LD2450 and LD2420, GPIO26/27 for LD2451. Pick other pins if these are reserved on your board.
- **XIAO ESP32-C3** — RX/TX on D9/D10.
- **ESP8266** — swapped UART0 on GPIO13/15. Connect a separate receiver to GPIO2 for logs because [UART1 only transmits](https://arduino-esp8266.readthedocs.io/en/latest/reference.html#serial).
- **Pico, Pico W and Pico 2** — use [Arduino-Pico](https://arduino-pico.readthedocs.io/en/latest/install.html) with `Serial1` on GP1/GP0 and USB Serial for logs.

### Radar baud rates and units

- **LD2450** uses 256000 baud by default. Position and distance are in mm, velocity in cm/s.
- **LD2451** uses 115200 baud. Distance is in m and speed in km/h. The driver caches five vehicles. Use `onTarget()` to process every reported vehicle. To change Bluetooth on firmware V1.13.25070114, see the [interactive Arduino example](https://github.com/Fiooodooor/HLK-LD245X/blob/main/examples/LD2451Bluetooth/LD2451Bluetooth.ino) and [bench results](https://github.com/Fiooodooor/HLK-LD245X/tree/main/test/hardware/ld2451).
- **LD2420** uses 115200 baud in these examples. Some firmware needs 256000. Range is in cm. Status mode can report presence before a range is available.

See the [UART protocol guide](https://github.com/Fiooodooor/HLK-LD245X/blob/main/PROTOCOLS.md) for commands, zone coordinates, direction conventions and firmware differences.

## Usage

This example listens to an LD2450 on an Arduino Mega. It leaves the sensor's settings unchanged.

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

`update()` returns true for a complete report, including one with no targets. A failed read leaves the previous report available. `getNrValidTargets()` counts detections. Slot IDs can have gaps, so scan all supported slots and check `isValid()`.

Use `format(false)` or `toJson(false)` to include an invalid target. The buffer overloads return -1 if the result will not fit. `toJsonArray()` includes the trailing NUL in its success length. `getZoneFilter()` returns a JSON object with `ZoneFiltering`, `z0`, `z1` and `z2` keys.

## Live radar viewer

The [Python viewer](https://github.com/Fiooodooor/HLK-LD245X/blob/main/tools/radar_viewer/README.md) runs on Windows and Linux. It accepts direct UART reports or the log format from the [Arduino sketches](https://github.com/Fiooodooor/HLK-LD245X/tree/main/examples). Use those sketches for plotting LD2450 and LD2451. The PlatformIO tracking and vehicle projects print human-readable summaries for the serial monitor.

Run either command from the repository root. The viewer is distributed with the repository, separately from the embedded library package.

```sh
python tools/radar_viewer/viewer.py --demo
python tools/radar_viewer/viewer.py --studio
```

LD2420 studio supports configuration readback, gate thresholds, XML profiles, noise scans and CSV replay. Opening an XML file leaves the module unchanged. Writing settings requires a direct UART connection and confirmation.

## Raspberry Pi

For Pi 3, 4 and 5 with 64-bit Linux, build the [headless C++ reader](https://github.com/Fiooodooor/HLK-LD245X/blob/main/tools/raspberry_pi/README.md) to print JSON reports from a USB-to-UART adapter. For Pico boards, follow the Arduino instructions above.

## Debugging and tuning

Library logs go to `Serial`. To redirect them, initialize another Arduino `Print` destination before starting the radar. For example, on a Mega with the radar on `Serial1`, use `Serial2` for logs.

```cpp
Serial2.begin(115200);
esphome::ld245x::Debug::setOutput(Serial2);
```

This applies to all radar instances. Keep the destination alive until you switch outputs. Use `Debug::setOutput(Serial)` to restore the default. Direct `Serial.print()` calls still use `Serial`.

Poll often and access each driver from one task at a time. The default receive ring adds 2048 bytes per instance. On small boards, check RAM use after compiling. To change the buffer size in PlatformIO, apply the flag to the whole project in `platformio.ini`.

```ini
build_flags = -DLD245X_RX_BUFFER_SIZE=1024
```

Apply the same flags to the sketch and library sources. A sketch-only definition can change the object layout. See [LD245X_Config.h](https://github.com/Fiooodooor/HLK-LD245X/blob/main/src/LD245X_Config.h) for the defaults.

- `LD245X_USE_CIRCULAR_BUFFER=0` selects the stream parser.
- `LD245X_USE_FAST_MATH=1` uses `hypotf`. With fast math enabled, `LD245X_USE_INTEGER_MATH=1` approximates the bearing. Distance still uses floating point.
- `LD245X_ENABLE_PERFORMANCE_STATS=1` enables counters with the ring buffer. They cannot detect bytes lost in the hardware UART.

```cpp
uint32_t bytesReceived = radar.getBytesReceived();
uint32_t framesProcessed = radar.getFramesProcessed();
uint32_t bufferOverruns = radar.getBufferOverruns();
uint32_t syncLosses = radar.getSyncLosses();
size_t bufferUsage = radar.getRxBufferUsage();
size_t bufferCapacity = radar.getRxBufferCapacity();
radar.resetPerformanceStats();
```

## Troubleshooting

- **Only the startup message appears.** Check sensor power, shared ground, TX to RX wiring, GPIO selection and radar baud.
- **Unreadable text.** Set the serial monitor to 115200 baud. Check the separate sensor baud against your firmware.
- **Port busy.** Close the monitor before opening the same port in the viewer or uploading firmware.

## Contributing

See the [build and test guide](https://github.com/Fiooodooor/HLK-LD245X/blob/main/test/README.md) before submitting a pull request. Include an example report or test for changes to a decoder. Report vulnerabilities privately using the [security policy](https://github.com/Fiooodooor/HLK-LD245X/blob/main/SECURITY.md).

Originally developed by [Fiooodooor](https://github.com/Fiooodooor) using Hi-Link protocol documentation. Released under the [BSD 3-Clause license](https://github.com/Fiooodooor/HLK-LD245X/blob/main/LICENSE).

[Release notes](https://github.com/Fiooodooor/HLK-LD245X/blob/main/CHANGELOG.md)

## Screenshots

The following views use simulated data. Select an image to open it at full size.

**LD2450 · Tracking three targets**

[![LD2450 · Tracking three targets](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/preview.png)](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/preview.png)

**LD2451 · Vehicle speed and bearing**

[![LD2451 · Vehicle speed and bearing](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/ld2451.png)](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/ld2451.png)

**LD2420 · Presence and distance**

[![LD2420 · Presence and distance](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/ld2420.png)](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/ld2420.png)

**LD2420 · Gate thresholds and XML settings**

[![LD2420 · Gate thresholds and XML settings](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/settings.png)](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/settings.png)

**LD2420 · Live energy across 16 gates**

[![LD2420 · Live energy across 16 gates](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/energy.png)](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/energy.png)

**LD2420 · Noise scan with mean and peak levels**

[![LD2420 · Noise scan with mean and peak levels](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/scan.png)](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/scan.png)

**LD2420 · Recorded gate energy and playback cursor**

[![LD2420 · Recorded gate energy and playback cursor](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/replay.png)](https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/1.0.0/tools/radar_viewer/replay.png)
