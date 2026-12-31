[Documentation](README.md) / PlatformIO

# PlatformIO on ESP32

PlatformIO manages the board toolchain, Arduino framework and library dependencies. Install [PlatformIO IDE for VS Code](https://platformio.org/install/ide?install=vscode) or [PlatformIO Core](https://platformio.org/install/cli).

## Choose a project

- [LD2450 · Track people](../extras/platformio/LD2450) — position, distance, bearing and radial speed for up to three targets.
- [LD2451 · Monitor vehicles](../extras/platformio/LD2451) — count vehicles, find the nearest approaching one and check the radar's alarm.
- [LD2420 · Detect presence](../extras/platformio/LD2420) — read presence and range, plus all 16 gate readings when energy mode is active.

Each directory includes wiring instructions, a sample report, `platformio.ini`
and `src/main.cpp`. For plots from console text use the
[Arduino sketches](arduino/setup.md) with the [Python viewer](../tools/radar_viewer/README.md).

## Run a project on ESP32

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

## Add the library to an existing project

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

## Buffer size

To change the receive buffer, set the same flag for the sketch and library.
In your `platformio.ini` environment, add

```ini
build_flags = -DLD245X_RX_BUFFER_SIZE=1024
```

See [buffer and timing](arduino/debugging.md#buffer-and-timing) for the trade-offs.
