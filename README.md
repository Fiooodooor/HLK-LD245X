# HLK-LD245X

[![License](https://img.shields.io/badge/license-BSD%203--Clause-blue.svg)](LICENSE)
[![Release](https://img.shields.io/github/v/release/Fiooodooor/HLK-LD245X)](https://github.com/Fiooodooor/HLK-LD245X/releases)  

## Description

This Arduino library reads Hi-Link radar reports and sends configuration commands over a UART.

| Sensor | Reports | Example baud rate | Distance unit in `RadarTarget::d` |
| --- | --- | --- | --- |
| LD2450 | Three target slots with position, speed and resolution | 256000 | mm |
| LD2451 | Vehicle reports, approach alarm, angle, speed and SNR | 115200 | m |
| LD2420 | Presence and range from status lines or binary energy reports | 115200 | cm |

See the [UART protocol guide](PROTOCOLS.md) for the command matrix, units,
firmware differences and examples. LD2451 caches five targets and can deliver
every record to a callback. LD2420 support is experimental. It includes status
lines, 16 gate energies and a caller-supplied debug map buffer. Check the baud
rate for your firmware.

## Live radar viewer

Open the [Python viewer](tools/radar_viewer/README.md) on Windows or Linux to plot
the examples' serial output or direct radar reports. Try the simulated display
without hardware or extra packages using Python 3.10+ with Tk.

```sh
python tools/radar_viewer/viewer.py --demo
```

For LD2420, start the [settings, live energy and scan panel](tools/radar_viewer/README.md#ld2420-studio)
with `python tools/radar_viewer/viewer.py --studio`. Importing an XML profile
does not change the connected module.

### Screenshots

These demo views use simulated data. Click any image for the full-size view.

| LD2450 · Tracking | LD2451 · Vehicles | LD2420 · Range |
| --- | --- | --- |
| [![Three tracked targets](tools/radar_viewer/preview.png)](tools/radar_viewer/preview.png) | [![Two vehicles with signed speeds](tools/radar_viewer/ld2451.png)](tools/radar_viewer/ld2451.png) | [![Presence and distance](tools/radar_viewer/ld2420.png)](tools/radar_viewer/ld2420.png) |

| LD2420 · Settings and thresholds | Live energy across 16 gates |
| --- | --- |
| [![Settings and XML profile](tools/radar_viewer/settings.png)](tools/radar_viewer/settings.png) | [![Live energy and thresholds](tools/radar_viewer/energy.png)](tools/radar_viewer/energy.png) |
| **Noise scan** | **Recording replay** |
| [![Mean and peak energy by gate](tools/radar_viewer/scan.png)](tools/radar_viewer/scan.png) | [![Recorded values and playback cursor](tools/radar_viewer/replay.png)](tools/radar_viewer/replay.png) |

## Raspberry Pi

- **Pi 3, 4 and 5 with 64-bit Linux**. Build the [headless C++ example](tools/raspberry_pi/README.md)
  to print JSON reports directly from a USB-to-UART adapter. No desktop required.
- **Pico, Pico W and Pico 2**. Install [Arduino-Pico](https://arduino-pico.readthedocs.io/en/latest/install.html),
  select your board and open [LD2450](examples/LD2450/LD2450.ino),
  [LD2451](examples/LD2451/LD2451.ino) or [LD2420](examples/LD2420/LD2420.ino).
  The sketches use [Serial1](https://arduino-pico.readthedocs.io/en/latest/serial.html)
  for radar data. Use the viewer in **Arduino** mode on the USB port.

## Hardware Compatibility

Choose a board with enough RAM and a free receive-capable UART. Connect the
sensor TX to the board RX, sensor RX to the board TX, and share ground.
Check the module datasheet for supply and logic levels. The examples use
these board pins and send logs at 115200 baud.

| Board | Radar RX / TX on board | Logs |
| --- | --- | --- |
| Arduino Mega | Serial1 | Serial |
| Pico / Pico W / Pico 2 | Serial1 GP1 / GP0 | USB Serial |
| ESP32 | Serial1 GPIO16 / GPIO17 for LD2450 and LD2420, GPIO26 / GPIO27 for LD2451 | Serial |
| XIAO ESP32-C3 | Serial1 D9 / D10 | Serial |
| ESP8266 | Swapped UART0 GPIO13 / GPIO15 | UART1 TX on GPIO2 |

Adjust the example pins for your board. On ESP8266 connect a separate UART
receiver to GPIO2 for diagnostics. [UART1 only transmits](https://arduino-esp8266.readthedocs.io/en/latest/reference.html#serial).
Keep radar traffic and debug output on separate ports.

## Dependencies

- None (uses standard Arduino `Serial` class)

## Installation

### Arduino Library Manager (Recommended)
1. Open the Arduino IDE.
2. Go to **Sketch > Include Library > Manage Libraries**.
3. Search for **HLK-LD245X** by Miłosz Linkiewicz.
4. Select version **1.0.0** and click **Install**.

With Arduino CLI, refresh the index and install the same release.

```sh
arduino-cli lib update-index
arduino-cli lib install "HLK-LD245X@1.0.0"
```

If the index is still updating, use the [1.0.0 release](https://github.com/Fiooodooor/HLK-LD245X/releases/tag/1.0.0)
and **Sketch > Include Library > Add .ZIP Library**.

### Manual Installation
1. Clone or download this repository from [GitHub](https://github.com/Fiooodooor/HLK-LD245X).
2. Copy the `HLK-LD245X` folder to your Arduino libraries directory (e.g., `Documents/Arduino/libraries/`).
3. Restart the Arduino IDE.

### PlatformIO
Add the [registry package](https://registry.platformio.org/libraries/fiooodooor/HLK-LD245X)
to the Arduino environment in `platformio.ini`.

```ini
lib_deps = fiooodooor/HLK-LD245X@1.0.0
```

To install the same source directly from the release tag, use
`lib_deps = https://github.com/Fiooodooor/HLK-LD245X.git#1.0.0`.
The [viewer](tools/radar_viewer/README.md) and [Linux reader](tools/raspberry_pi/README.md)
are available separately in the repository.

## Usage

Use `#include <HLK-LD245X.h>` for all three drivers or include the header for your sensor directly.

### Basic Example
On an Arduino Mega, connect one LD2450 to `Serial1`.

```cpp
#include <LD2450.hpp>
using namespace esphome::ld245x;

LD2450 radar;

void setup() {
  Serial.begin(115200);
  Serial1.begin(LD2450_SERIAL_SPEED);
  radar.begin(Serial1);
}

void loop() {
  if (!radar.update()) return;
  for (uint8_t i = 0; i < radar.getSensorSupportedTargetCount(); ++i) {
    const auto target = radar.getTarget(i);
    if (target.isValid()) Serial.println(target.format());
  }
}
```

`update()` returns true for a complete report, including one with no targets.
`getNrValidTargets()` counts detections. Slot IDs can have gaps, so scan all
supported slots and check `isValid()`. A failed read leaves the previous report
available. Use `format(false)` or `toJson(false)` to include an invalid target.
The buffer overloads return -1 if the result will not fit. `toJsonArray()`
includes the trailing NUL in its success length. `getZoneFilter()` returns
a JSON object with `ZoneFiltering`, `z0`, `z1` and `z2` keys.

See the [examples](examples/) for per-board wiring and configuration commands.

### Debug output

Library logs go to `Serial` by default. To use another Arduino `Print`
destination, initialize it in `setup()` before starting the radar. For example,
on a Mega with the radar on `Serial1` you can use `Serial2` for logs.

```cpp
Serial2.begin(115200);
esphome::ld245x::Debug::setOutput(Serial2);
```

The setting applies to all radar instances. Keep the destination alive until
you switch outputs. Call `esphome::ld245x::Debug::setOutput(Serial)` to restore
the default. Direct `Serial.print()` calls in your sketch still use `Serial`.

## Performance Features & Configuration

### Circular Buffer

The ring buffer is filled while the driver polls the UART. Poll often enough
to avoid overflowing the board's hardware receive buffer. Access each driver
from one task at a time, or synchronize access externally.

Set options in `src/LD245X_Config.h` or pass compiler flags to **both** the
sketch and library sources. Defining a flag only in a sketch can give the
library a different object layout.

```cpp
#define LD245X_USE_CIRCULAR_BUFFER 1    // Enable circular buffer (default: 1)
#define LD245X_RX_BUFFER_SIZE 2048      // Buffer size in bytes (default: 2048)
```

**Usage with Performance Monitoring on ESP32**
```cpp
void loop() {
  if (radar.update()) {
    // Process targets...
  }

  // Optional: Monitor buffer usage
  if (radar.getBufferOverruns() > 0) {
    Serial.printf("Warning: %lu buffer overruns detected\n",
                  static_cast<unsigned long>(radar.getBufferOverruns()));
  }

  Serial.printf("Buffer usage: %zu/%zu bytes\n",
                radar.getRxBufferUsage(),
                radar.getRxBufferCapacity());
}
```

### Math Optimizations

The library uses optimized mathematical operations for faster target calculations:

**Features:**
- Uses `hypot()` instead of `sqrt(pow(x,2) + pow(y,2))` for distance calculation
- Uses `atan2f()` (single precision) instead of `atan2()` for angle calculation
- Optional integer approximation for the bearing. Distance still uses floating point.

**Configuration:**
```cpp
#define LD245X_USE_FAST_MATH 1        // Enable optimized math (default: 1)
#define LD245X_USE_INTEGER_MATH 0     // Use integer-only math (default: 0)
```

### Performance Statistics

These counters require the ring buffer and performance statistics. They cannot detect bytes lost by the underlying hardware UART.

**Configuration:**
```cpp
#define LD245X_ENABLE_PERFORMANCE_STATS 1  // Enable stats (default: 1)
```

**Available Metrics:**
```cpp
uint32_t bytesReceived = radar.getBytesReceived();
uint32_t framesProcessed = radar.getFramesProcessed();
uint32_t bufferOverruns = radar.getBufferOverruns();
uint32_t syncLosses = radar.getSyncLosses();
size_t bufferUsage = radar.getRxBufferUsage();

// Reset statistics
radar.resetPerformanceStats();
```

### Memory Usage

**Default Configuration (per sensor):**
- LD2450 base: ~1.2 KB
- With circular buffer: ~3.2 KB (adds 2 KB buffer)
- Arduino Mega (8KB RAM): ~40% per sensor
- ESP32 (520KB RAM): Negligible impact

**Optimization Options:**
- Reduce buffer size: `#define LD245X_RX_BUFFER_SIZE 1024` (minimum 512 bytes recommended)
- Disable performance stats: `#define LD245X_ENABLE_PERFORMANCE_STATS 0`
- Disable circular buffer: `#define LD245X_USE_CIRCULAR_BUFFER 0` (reverts to original behavior)

## Troubleshooting

- **No data received**: Check wiring, baud rate, and power supply. Ensure TX/RX are not swapped.
- **Garbled output**: Verify baud rate matches the model and firmware.
- **Compilation errors**: Ensure Arduino IDE version >= 1.8.0.
- **Sensor not responding**: Reset the sensor by powering it off/on.

## Tests and security

Follow the [build and test guide](test/README.md) to reproduce the native and board checks.
Report potential vulnerabilities privately using the [security policy](SECURITY.md).

## Contributing

Contributions are welcome! Please fork the repository, make changes, and submit a pull request. For major changes, open an issue first.

1. Fork the project.
2. Create a feature branch (`git checkout -b feature/AmazingFeature`).
3. Commit changes (`git commit -m 'Add some AmazingFeature'`).
4. Push to the branch (`git push origin feature/AmazingFeature`).
5. Open a Pull Request.

## License

This project is licensed under the **BSD 3-Clause** License. See the [LICENSE](LICENSE) file for details.

## Credits

* Original library implementation by *Fiooodooor*.
* Based on Hi-Link LD2450, LD2451 and LD2420 documentation.
* Thanks to the open-source Arduino and PlatformIO communities for examples and tooling support.

---

[Release notes](CHANGELOG.md)

