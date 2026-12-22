# Live radar viewer

The viewer draws the current targets from an Arduino example or a radar connected directly to a serial port. It runs locally on Windows and Linux with Python 3.10+ and Tk. Run these commands from the repository root.

![LD2450 demo with distance, angle and speed for three targets](preview.png)

## Try it without hardware

Run `python tools/radar_viewer/viewer.py --demo` on Windows or `python3 tools/radar_viewer/viewer.py --demo` on Linux. No serial package is needed. Select a sensor and change **Range** to zoom. Targets outside the plot remain in the list.

If Tk is missing, enable Tcl/Tk in the Windows Python installer or install the Tk package matching your Python on Linux. On Debian or Ubuntu use `sudo apt install python3-tk python3-venv`.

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

Select **Radar UART** if the serial port carries the sensor's own reports. Use the appropriate baud for your firmware. The viewer only reads data and sends no configuration commands. Opening a port may reset some Arduino boards.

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
