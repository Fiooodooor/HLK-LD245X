[Documentation](README.md) / Raspberry Pi

# Raspberry Pi

Choose the instructions for the operating environment on your board.

## Pi 3, 4 and 5 with 64-bit Linux

The [headless C++ reader](../tools/raspberry_pi/README.md) prints one JSON
array per report. It opens a USB-to-UART adapter read-only. Connect radar TX
to adapter RX and share ground. Check the power and logic levels for your
module. Leave the adapter TX disconnected.

From the repository root, with CMake and a C++ compiler installed, build the
reader and run it with your model and serial device.

```sh
cmake -S tools/raspberry_pi -B build/pi
cmake --build build/pi -j2
./build/pi/radar LD2450 /dev/ttyUSB0
```

Replace `LD2450` with `LD2451` or `LD2420` as needed. The last optional
argument sets the baud rate. See [build and run](../tools/raspberry_pi/README.md#build-and-run)
for dependencies, port selection and the test suite.

## Pico, Pico W and Pico 2

Install [Arduino-Pico](https://arduino-pico.readthedocs.io/en/latest/install.html)
and select your board in Arduino IDE. Follow the [Arduino setup guide](arduino/setup.md)
using GP1 for RX, GP0 for TX and USB Serial for logs. Open the
[sketch matching the module](../examples) and monitor at 115200 baud.
