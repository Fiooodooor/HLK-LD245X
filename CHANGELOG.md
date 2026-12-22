# HLK-LD245X 1.0.1

- Open a standalone PlatformIO project for [LD2450 tracking](https://github.com/Fiooodooor/HLK-LD245X/tree/1.0.1/extras/platformio/LD2450), [LD2451 vehicles](https://github.com/Fiooodooor/HLK-LD245X/tree/1.0.1/extras/platformio/LD2451) or [LD2420 presence](https://github.com/Fiooodooor/HLK-LD245X/tree/1.0.1/extras/platformio/LD2420). Each project includes ESP32 wiring, sample output and a buildable configuration.
- Start with the Arduino and PlatformIO instructions at the top of the README. Screenshots load directly from GitHub and the setup instructions use lists for narrow registry pages.
- CI installs the packaged library and builds all three projects from the archive. The driver sources and UART behavior are unchanged from 1.0.0.

# HLK-LD245X 1.0.0

## Radar drivers

- LD2450 now uses signed two's complement for zone coordinates and sign-magnitude for live reports. Read back the filter mode and all three zones. Recheck any zones written by an older library.
- LD2451 supports detection and sensitivity settings, the approach alarm, five cached vehicles and a callback for every reported vehicle.
- Experimental LD2420 support covers presence and range, 16 gate energies, debug maps and configuration commands. Check your firmware and parameter map before writing settings.
- Include `HLK-LD245X.h` for all drivers. Individual sensor headers remain available. Match the UART speed to the module and use a board with enough RAM for the receive buffer.

## Examples and tools

- Arduino examples cover Mega, ESP32, XIAO ESP32-C3, ESP8266 and Raspberry Pi Pico, Pico W and Pico 2.
- The [Windows and Linux viewer](https://github.com/Fiooodooor/HLK-LD245X/tree/1.0.0/tools/radar_viewer) plots live reports. LD2420 studio adds XML profiles, threshold editing, noise scans and CSV replay.
- The [Raspberry Pi reader](https://github.com/Fiooodooor/HLK-LD245X/tree/1.0.0/tools/raspberry_pi) prints JSON reports over a read-only serial connection.

See the [protocol guide](https://github.com/Fiooodooor/HLK-LD245X/blob/1.0.0/PROTOCOLS.md) for wire formats, units and firmware limitations. Tests use simulated serial data. Physical validation is still needed for each board and sensor combination.
