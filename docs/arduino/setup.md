[Documentation](../README.md) / Arduino

# Install and wire the radar

Use a board with a free hardware UART for the radar and a separate console for
logs. The examples below use the Arduino core for your board and have no
additional library dependencies.

## Installation

In Arduino IDE, use Boards Manager to install the core for your board. In
Library Manager, search for **HLK-LD245X** by Miłosz Linkiewicz and install it.
Choose your board and port under **Tools**. Open **File → Examples → HLK-LD245X**
and select the example matching the label on your module.

| Example | Radar baud in the sketch | What happens at startup |
| --- | ---: | --- |
| [LD2450](../../examples/LD2450/LD2450.ino) | 256000 | Requests multi-target tracking and queries mode, firmware, MAC and zones |
| [LD2451](../../examples/LD2451/LD2451.ino) | 115200 | Queries firmware, detection and sensitivity |
| [LD2420](../../examples/LD2420/LD2420.ino) | 115200 | Queries firmware and serial number |

The [read-only LD2450 sketch](reading.md#read-only-ld2450-sketch) skips
configuration. The separate [LD2451Bluetooth sketch](../../examples/LD2451Bluetooth/LD2451Bluetooth.ino)
is for [deliberate Bluetooth changes](../configuration.md#ld2451-bench-results).

## Wiring

Disconnect power before wiring. Check the module's supply and UART logic levels
against your board. The diagram shows the UART signals and shared ground.
Follow the module's documentation for its power supply.

![Radar TX to board RX for reports, board TX to radar RX for commands, and a shared ground](../assets/uart-wiring.svg)

Use both signal wires for the bundled Arduino sketches. For the
[read-only sketch](reading.md#read-only-ld2450-sketch) and the
[PlatformIO examples](../platformio.md), you can omit the command wire.
The table lists the pins on the **board**.

| Board | Radar TX → board RX | Radar RX ← board TX | Log output |
| --- | --- | --- | --- |
| Arduino Mega 2560 | RX1 (19) | TX1 (18) | USB Serial |
| ESP32 Dev Module, LD2450 or LD2420 | GPIO16 | GPIO17 | USB Serial |
| ESP32 Dev Module, LD2451 | GPIO26 | GPIO27 | USB Serial |
| XIAO ESP32-C3 | D9 | D10 | USB Serial |
| ESP8266, swapped UART0 | GPIO13 | GPIO15 | UART1 TX on GPIO2 |
| Pico, Pico W or Pico 2 with [Arduino-Pico](https://arduino-pico.readthedocs.io/en/latest/install.html) | GP1 | GP0 | USB Serial |

For ESP8266, connect a separate serial receiver to GPIO2 and share ground.
[UART1 only transmits](https://arduino-esp8266.readthedocs.io/en/latest/reference.html#serial).
If the ESP32 pins are reserved, change the RX and TX arguments in the
corresponding board branch of `setup()`.

## First upload

Upload the example. Set Serial Monitor to **115200 baud** for the console.
The radar port uses its own rate from the first table. If your LD2420 uses
256000 baud, replace `LD2420_SERIAL_SPEED` in the sketch's active
`RADAR_SERIAL.begin(...)` call with `256000`. Leave the console at 115200.

Look for the [output for your model](reading.md#serial-monitor-output).
For a quiet console, see [troubleshooting](debugging.md).

## Arduino CLI and manual installs

To install a specific release using Arduino CLI, run

```sh
arduino-cli lib update-index
arduino-cli lib install "HLK-LD245X@1.0.2"
```

For a manual install, download `HLK-LD245X-1.0.2.zip` from the
[1.0.2 release](https://github.com/Fiooodooor/HLK-LD245X/releases/tag/1.0.2) and
select **Sketch → Include Library → Add .ZIP Library**.
