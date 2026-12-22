# Live radar viewer

The viewer draws the current targets from an Arduino example or a radar connected directly to a serial port. It runs locally on Windows and Linux with Python 3.10+ and Tk. Run these commands from the repository root.

![LD2450 demo with distance, angle and speed for three targets](preview.png)

## Try it without hardware

Run `python tools/radar_viewer/viewer.py --demo` on Windows or `python3 tools/radar_viewer/viewer.py --demo` on Linux. No serial package is needed. Select a sensor and change **Range** to zoom. Targets outside the plot remain in the list.

If Tk is missing, enable Tcl/Tk in the Windows Python installer or install the Tk package matching your Python on Linux. On Debian or Ubuntu use `sudo apt install python3-tk python3-venv`.

| LD2451 vehicle tracking | LD2420 range |
| --- | --- |
| [![Vehicle speeds and bearings](ld2451.png)](ld2451.png) | [![Range without an angle](ld2420.png)](ld2420.png) |

## LD2420 studio

Run `python tools/radar_viewer/viewer.py --studio` to open the studio in demo mode. You can also select LD2420 in the main window and click **LD2420 studio**. The windows share a connection. Demo does not require pySerial.

![LD2420 settings, XML fields and simulated gate readings](settings.png)

### Inspect a profile or read the radar

**Open XML** imports a Hi-Link AppConfig into the editor. The bundled [example profile](ld2420-example.xml) starts at 256000 baud, gates 0 through 12 and a 30 s delay. **Use baud** copies the profile baud to the disconnected Radar UART controls. **Save XML** writes the edited profile to a path you choose. Imported file paths are retained as metadata. They are never opened automatically. Check these values before sharing exported XML.

1. Select **Radar UART** and connect directly to an LD2420 with the [application parameter map](../../PROTOCOLS.md#ld2420). Close other tools using the port.
2. On **Settings**, click **Read sensor** to replace the editor's 35 radar parameters. Save the original readout to XML before editing. The editor shows the gate index, nominal offset in 0.70 m steps, trigger and hold thresholds, and current energy if available.
3. Edit the values or open a saved XML after the read. **Write changes** asks for confirmation, checks the sensor again, sends changed values only and verifies readback. A failure can leave earlier changes applied. Read the device again before retrying.
4. The studio expects protocol version 2 with application parameter IDs 00, 01, 04, 10 through 1F and 20 through 2F. Only use writes with compatible firmware. XML supports delays up to 65535, while UART writes use 0 through 255 s. Frame counts and baud are profile fields only. Other XML sections are preserved without assigning undocumented meanings to their flags.

### Live energy, scan and replay

![Gate energies in demo mode with trigger and hold markers](energy.png)

- **Live energy** displays all 16 readings, thresholds from the editor, linear or logarithmic scaling and a freeze control. The XML limit uses the DataProcess peak setting. **Energy mode** and **Status mode** send a mode change only after confirmation on a direct connection. Mode changes may persist. The Arduino input supports monitoring through the updated LD2420 sketch's `Gates:` lines when the radar is already in energy mode.
- **Noise scan** records an empty area. Choose the gate range and duration, then press **Start scan**. One frame contains every gate, so the selected interval is sampled simultaneously. The graph shows mean and peak values. The maximum is 100,000 samples or 3600 s. **Save CSV** exports elapsed seconds, source and the selected gate columns.
- **Replay** opens a studio CSV or the last scan in memory. Select a gate, play or pause, hover for individual values and click to seek. Demo files are marked as simulated. The vendor's proprietary recording folders are not supported.

![Noise scan in progress with mean and peak energy for gates 2 through 13](scan.png)

![Recorded gate energy with playback cursor](replay.png)

## Live connection

1. Upload the matching [Arduino sketch](../../examples) and close Serial Monitor and any other program using that port.
2. Install pySerial with one of the command sequences below. Start the viewer.
3. Choose the **Sensor**, set **Input** to **Arduino**, then select the board's **Port** and click **Connect**. The port list refreshes when opened. You can also type a device path. The sketches print at 115200 baud. On ESP8266, use the separate UART1 log output from [the wiring guide](../../README.md#hardware-compatibility).
4. **Disconnect** releases the port. Changing the sensor or input also disconnects. Changing the plot range keeps the stream open.

### Windows (PowerShell)

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r tools/radar_viewer/requirements.txt
.\.venv\Scripts\python.exe tools/radar_viewer/viewer.py
```

### Linux

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r tools/radar_viewer/requirements.txt
.venv/bin/python tools/radar_viewer/viewer.py
```

If port access is denied, check the device permissions and your distribution's serial group membership. Run the viewer as your regular user.

### Direct radar connection

Select **Radar UART** if the serial port carries the sensor's own reports. Use the appropriate baud for your firmware. Normal viewing is read-only. Direct LD2420 studio operations can send commands when explicitly selected. Opening a port may reset some Arduino boards.

| Sensor | Direct baud default | Reports and display |
| --- | --- | --- |
| LD2450 | 256000 | Three slots, distance in metres, bearing from forward and speed in m/s |
| LD2451 | 115200 | Vehicle positions and speed in km/h. Positive speed indicates approach under the [driver convention](../../PROTOCOLS.md#ld2451-example) |
| LD2420 | 115200 | ON, OFF, Range and binary energy reports. A single scale shows range in metres without inventing a bearing. Older firmware may need 256000 baud |

Use the same Python executable that installed pySerial. For example, with the virtual environment active, these commands open the port immediately.

```sh
python tools/radar_viewer/viewer.py --model LD2450 --port COM4
python tools/radar_viewer/viewer.py --model LD2451 --direct --port /dev/ttyUSB0
python tools/radar_viewer/viewer.py --model LD2420 --direct --port /dev/ttyUSB1 --baud 256000
```

Slot numbers are indexes within a report and can change between frames. The Arduino examples print valid slots separately. Entries expire after 1.6 seconds without a reading. A complete raw report replaces all slots immediately. Silence can mean no targets, a quiet sensor or an interrupted connection. Check the input type and baud if the viewer keeps waiting.

## Tests

With pySerial installed, run `python -m unittest discover -s tools/radar_viewer -v`. The desktop tests require a display. For headless Linux use `xvfb-run -a python -m unittest discover -s tools/radar_viewer -v`. Tests use simulated data, a pySerial loopback and a POSIX pseudo-terminal where available.
