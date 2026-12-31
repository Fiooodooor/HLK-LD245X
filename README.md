# <img src="https://raw.githubusercontent.com/Fiooodooor/HLK-LD245X/18414a7b4744f975ff9a6af3209f77d627684bba/docs/assets/hlk-ld245x.png" alt="HLK-LD245X" width="360">

Arduino library for Hi-Link UART radars. Track people with **LD2450**, measure vehicle speed with **LD2451** or detect presence with **LD2420** (experimental).

## Quick start

1. In Arduino IDE, install **HLK-LD245X** from **Library Manager**.
2. Select your board and port. Open **File → Examples → HLK-LD245X** and choose your radar model.
   The LD2450 sketch requests multi-target mode at startup. To preserve the current mode, use the [read-only sketch](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/reading.md#read-only-ld2450-sketch).
3. With power off, follow the [wiring guide](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/setup.md#wiring) for your board. Check the radar baud rate in the sketch.
4. Upload the sketch and open **Serial Monitor** at **115200 baud**. Look for a target line or an LD2420 presence report.

## Arduino guides

- [Installation, board pins and baud rates](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/setup.md)
- [Read targets and interpret serial output](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/reading.md)
- [Configure a radar](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/configuration.md) · [Troubleshooting and tuning](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/arduino/debugging.md)

## Other platforms and tools

[PlatformIO](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/platformio.md) · [Raspberry Pi](https://github.com/Fiooodooor/HLK-LD245X/blob/main/docs/raspberry-pi.md) · [Python viewer and demo](https://github.com/Fiooodooor/HLK-LD245X/blob/main/tools/radar_viewer/README.md)

[All documentation](https://github.com/Fiooodooor/HLK-LD245X/tree/main/docs) · [Releases](https://github.com/Fiooodooor/HLK-LD245X/releases) · [BSD 3-Clause](https://github.com/Fiooodooor/HLK-LD245X/blob/main/LICENSE)
