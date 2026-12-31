# Headless Raspberry Pi reader

Use the library directly from C++ on 64-bit Raspberry Pi OS. The example reads a
radar through a USB-to-UART adapter and prints one JSON array per report. It
opens the port read-only and sends no configuration commands.

## Build and run

From the repository root on the Pi, install the build tools and compile the reader.

```sh
sudo apt install build-essential cmake python3
cmake -S tools/raspberry_pi -B build/pi
cmake --build build/pi -j2
ctest --test-dir build/pi --output-on-failure
```

Connect the module TX to the adapter RX and use a common ground. Follow the
module documentation for supply and signal levels. Leave the adapter TX
disconnected. Use an adapter capable of the selected baud rate and close any
other serial monitor. List available ports with `ls -l /dev/serial/by-id/`.
Use a numbered ttyUSB, ttyACM, ttyAMA or ttyS device, or a stable link to one.
The reader also accepts numbered Linux pseudo-terminals for testing. It checks
the resolved device path before opening it. Run one command at a time and
press Ctrl+C to stop.

```sh
./build/pi/radar LD2450 /dev/ttyUSB0
./build/pi/radar LD2451 /dev/ttyUSB0
./build/pi/radar LD2420 /dev/ttyUSB0 256000
```

The optional last argument overrides the baud rate. Defaults are 256000 for
LD2450 and 115200 for LD2451 and LD2420. If access is denied, check membership
in the device's serial group. If no output appears, check the selected model,
baud and output mode. The reader accepts direct sensor data. For logs from an
Arduino or Pico sketch, use the [viewer](../../docs/radar-viewer.md#arduino-connection) in Arduino mode.

## Read the output

`[]` means a report contained no valid targets. A silent connection produces
no output. Diagnostics go to stderr, so stdout can be redirected to a JSON
Lines file or piped into another program.

| Module | distance | velocity | Notes |
| --- | --- | --- | --- |
| LD2450 | mm | cm/s | x and y in mm |
| LD2451 | m | km/h | All vehicles via the target callback |
| LD2420 | cm | unavailable | Presence or range only. ON can arrive before the first range |

See [main.cpp](main.cpp) for the read loop and the [protocol guide](../../PROTOCOLS.md)
for field conventions. The small Linux adapter in `compat/` is private to this
example and uses the default circular buffer. Arduino builds use their own core.

## Coverage

CI builds and runs the example and the native test suite on Linux ARM64 with
[CPU targets for Pi 3, 4 and 5](https://www.raspberrypi.com/documentation/computers/processors.html).
A pseudo-terminal feeds fragmented packets, six simultaneous vehicles and
presence transitions through the real driver. This checks software behavior.
USB adapters, GPIO wiring and physical range still need testing on the device.
