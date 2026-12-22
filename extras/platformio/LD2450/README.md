# LD2450 · People tracking

Use a classic ESP32 Dev Module with GPIO16 available. Power the radar according
to its datasheet, share ground and connect sensor TX to GPIO16 (RX).
Verify UART logic levels before connecting. The reader sends no commands.
Leave the sensor RX disconnected. Change the pins in `src/main.cpp` if needed.

Open this folder in PlatformIO IDE, or run these commands from this folder
with PlatformIO Core. The first build installs the Arduino framework and library.

```sh
pio run
pio run -t upload
pio device monitor
```

The radar UART uses 256000 baud. The USB monitor uses 115200 baud.
If only the startup line appears, check the selected port, power, RX pin and radar baud.

## Example output

```text
Slot 0 | x=-3000 mm y=4000 mm | range=5000 mm | -37 deg | -125 cm/s
```

A valid slot gives lateral and forward positions, range, bearing and signed radial velocity. Empty reports print `No targets`. A timeout produces no report. A person can move between slots.
