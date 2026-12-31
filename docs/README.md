<img src="assets/hlk-ld245x.png" width="320" alt="HLK-LD245X">

# HLK-LD245X documentation

Start with the [Arduino quick start](../README.md#quick-start) or jump straight to a task.

| I want to… | Start here |
| --- | --- |
| Install the Arduino library and connect a board | [Setup and wiring](arduino/setup.md) |
| Write an Arduino sketch and read its output | [Reading targets](arduino/reading.md) |
| Check a quiet serial port or reduce RAM use | [Troubleshooting and tuning](arduino/debugging.md) |
| Build an ESP32 project with PlatformIO | [PlatformIO projects](platformio.md) |
| Plot live or simulated data and inspect LD2420 settings | [Python Radar Viewer](radar-viewer.md) |
| Read range, speed or gate energy | [Reports and charts](reports.md) |
| Query a radar or check a command reply | [Configuration sessions](configuration.md) |
| Find a command or verify its units | [UART reference](../PROTOCOLS.md) |
| Choose between a Raspberry Pi and Pico | [Raspberry Pi](raspberry-pi.md) |

## Pick one input

A radar sends its own protocol. A microcontroller running one of the bundled
Arduino sketches translates those bytes into text. Select the input matching
the bytes arriving at your serial port.

```mermaid
flowchart TD
    R["Radar TX"] --> B["Microcontroller RX"]
    R --> U["USB to UART adapter RX"]
    B --> C["C++ driver and Arduino sketch"]
    C --> T["USB console text · 115200 baud"]
    T --> A["Viewer · Arduino input"]
    U --> D["Viewer · Radar UART input"]
    U --> P["Raspberry Pi reader · C++"]
    P --> J["JSON array per report"]
    A --> V["Radar Viewer · Python and Tk"]
    D --> V
    S["Simulated reports"] --> V
```

The branches are alternatives. Close other serial tools before opening the same
port. For configuration, also connect the host TX to radar RX and share ground.
The headless Pi reader only receives data.

- **Arduino input** parses the [Arduino sketches](../examples)' console lines.
  The [PlatformIO projects](../extras/platformio) print human-readable summaries.
  Use the Arduino sketches for the viewer's text format.
- **Radar UART** decodes the wire format in [Python](../tools/radar_viewer/radar.py).
  Select the model and its actual baud rate. A complete raw report replaces the
  previous display. Arduino slot lines arrive separately and expire after 1.6 s.
- **Demo** generates samples locally. From the repository root, run
  `python tools/radar_viewer/viewer.py --demo` with Python 3.10+ and Tk.
  For LD2420 thresholds and replay, replace `--demo` with `--studio`.

## Follow a report through the C++ driver

Start the UART at the module's baud rate, then pass the stream to `begin()`.
The diagram follows the default buffered receive path. Call `update()` frequently.
A call can wait for data, so budget for timeouts in your application.

```mermaid
flowchart TD
    A["Call update()"] --> M{Model}
    M -->|LD2450 or LD2451| B["Buffer bytes and find header"]
    B --> H{Frame type}
    H -->|Command| K["Check command ACK"]
    H -->|Report| F["Check layout and footer"]
    H -->|No match| S["Keep header prefix"]
    S -->|Time left| B
    F -->|Valid| T["Decode target slots"]
    F -->|Invalid, time left| B
    M -->|LD2420| L["Read line or frame"]
    L -->|Valid status or energy| T
    L -->|Debug map| X["Skip map and return false"]
    T --> N["Count valid slots and return true"]
```

An ACK can satisfy a waiting command. It never counts as a fresh radar report.
If the receive window expires without an accepted report, `update()` returns
`false`. A successful update can have **zero** targets. Keep the time of the
last accepted report separately if your application needs to detect a stale sensor.

| Code | Responsibility |
| --- | --- |
| [LD245X.cpp](../src/LD245X.cpp) and [CircularBuffer.hpp](../src/CircularBuffer.hpp) | Read the stream, find headers and separate replies from reports |
| [LD2450](../src/LD2450.cpp), [LD2451](../src/LD2451.cpp), [LD2420](../src/LD2420.cpp) | Validate model-specific data and update the cache |
| [RadarTarget.cpp](../src/RadarTarget.cpp) | Convert tracking and vehicle records into fields with model-specific units |
| [LD245X_Config.h](../src/LD245X_Config.h) | Select the buffered or direct stream implementation and math options |

## Check a result

If the viewer stays empty, first check whether the port carries console text
or raw bytes. Then compare a report with the [worked examples](reports.md).
If reports arrive but a setting does not change, follow the
[command sequence](configuration.md) and check readback.

GitHub renders the Mermaid blocks in these pages. The SVG charts work offline.
To rebuild them with Python 3.10+ and the standard library, run
`python docs/charts.py` from the repository root. See the [native test guide](../test/README.md)
for the simulated UART tests.

## Project resources

See the [build and test guide](../test/README.md) before submitting a pull request.
Include a sample report or a test for decoder changes. Follow the
[security policy](../SECURITY.md) for private vulnerability reports.

[Release notes](../CHANGELOG.md) · [BSD 3-Clause license](../LICENSE) · [Project author](https://github.com/Fiooodooor)
