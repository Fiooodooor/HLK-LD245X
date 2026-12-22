# LD2451 · Vehicle monitoring

Use a classic ESP32 Dev Module with GPIO26 available. Power the radar according
to its datasheet, share ground and connect sensor TX to GPIO26 (RX).
Verify UART logic levels before connecting. The reader sends no commands.
Leave the sensor RX disconnected. Change the pins in `src/main.cpp` if needed.

Open this folder in PlatformIO IDE, or run these commands from this folder
with PlatformIO Core. The first build installs the Arduino framework and library.

```sh
pio run
pio run -t upload
pio device monitor
```

The radar UART uses 115200 baud. The USB monitor uses 115200 baud.
If only the startup line appears, check the selected port, power, RX pin and radar baud.

## Example output

```text
Vehicles: 2 | Approach alarm: on | Nearest approaching: 40 m at 60 km/h | 10 deg | SNR 21
```

The callback scans every reported vehicle, even beyond the five cached slots. Positive speed means approaching in the driver's convention. The nearest approaching vehicle and the module's own alarm are separate observations. Mounting and firmware can affect direction, so verify it against a known pass.
