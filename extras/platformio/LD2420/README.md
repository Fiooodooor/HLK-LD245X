# LD2420 · Presence and gate energy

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

The radar UART uses 115200 baud. The USB monitor uses 115200 baud.
If only the startup line appears, check the selected port, power, RX pin and radar baud.

## Example output

```text
ON, distance (cm) = 142
Gates: 300 180 476 215 122 90 61 48 36 27 19 11 8 7 6 5
```

Status firmware can send `ON` before reporting a distance. In energy mode, each `Gates:` line contains raw readings for gates 0 through 15. Use the Python viewer in Arduino mode to plot them. If your firmware uses 256000 baud, change `radarBaud` in `src/main.cpp`. Leave the serial monitor at 115200.
