[Documentation](README.md) / Python Radar Viewer

# Python Radar Viewer

Use this Windows and Linux desktop app to see where a target is, how fast a vehicle
is moving or which LD2420 gates report energy. You can try it with simulated data,
read the console of an Arduino sketch or connect a radar directly to a serial port.

[Demo](#try-it-without-hardware) · [Connect a sensor](#live-connection) · [LD2420 Studio](#ld2420-studio) · [Troubleshooting](#troubleshooting)

![Simulated LD2450 targets with their distances, bearings and speeds](../tools/radar_viewer/preview.png)

## Try it without hardware

[Download the repository](https://github.com/Fiooodooor/HLK-LD245X/archive/refs/heads/main.zip)
and extract it, or use an existing checkout. The desktop app ships in
[`tools/radar_viewer`](../tools/radar_viewer), separately from the embedded
library. Run the commands on this page from the repository root.

Use Python 3.10+ with Tk. Demo mode needs no serial adapter or extra Python packages.

**Windows PowerShell**

```powershell
python tools/radar_viewer/viewer.py --demo
```

**Linux**

```sh
python3 tools/radar_viewer/viewer.py --demo
```

Select a **Sensor** and adjust **Range**. Targets outside the plot remain
in the list. Changing the plot range only changes the display. It leaves the
radar's detection settings alone. All screenshots on this page use simulated data.

| Sensor | What to look for |
| --- | --- |
| LD2450 | Up to three slots. Read range in metres, bearing from forward and radial speed in m/s. |
| LD2451 | Read range in metres and speed in km/h. Under the [driver convention](../PROTOCOLS.md#ld2451-example), positive speed means approach. |
| LD2420 | A single scale shows presence and range in metres. The sensor supplies no bearing. |

| LD2451 vehicle tracking | LD2420 presence and range |
| --- | --- |
| [![Two vehicles with signed speeds](../tools/radar_viewer/ld2451.png)](../tools/radar_viewer/ld2451.png) | [![Presence with a distance scale](../tools/radar_viewer/ld2420.png)](../tools/radar_viewer/ld2420.png) |

## Live connection

Choose **Input** by what the port carries. Only one program can use a serial
port at a time. Close Serial Monitor and any other tools using the port.

| Input | Data source | Baud rate | Available actions |
| --- | --- | --- | --- |
| Demo | Generated reports | None | Explore plots, profiles, scans and replay |
| Arduino | Console text from the [bundled sketches](../examples) | 115200 | Monitor reports and LD2420 `Gates:` lines |
| Radar UART | Module connected through a USB-to-UART adapter | Match the module | Monitor raw reports and access LD2420 commands in Studio |

### Install serial support

Use one of these sequences to install pySerial into a local environment and open
the viewer. The app starts in Demo until you select a live input.

**Windows PowerShell**

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r tools/radar_viewer/requirements.txt
.\.venv\Scripts\python.exe tools/radar_viewer/viewer.py
```

**Linux**

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r tools/radar_viewer/requirements.txt
.venv/bin/python tools/radar_viewer/viewer.py
```

### Arduino connection

1. Upload the [Arduino example for your model](arduino/setup.md#installation).
   For LD2450 and LD2451, use the bundled Arduino sketches for the expected
   [console format](arduino/reading.md#serial-monitor-output). The LD2450 and LD2451 PlatformIO
   projects print different summaries.
2. Select your **Sensor**, choose **Arduino** as the input and select the board's
   **Port**. On ESP8266, use the [separate UART1 log receiver](arduino/setup.md#wiring).
3. Click **Connect**. Opening the port may reset the board. Allow the sketch to
   start, then check for a target. Click **Disconnect** before uploading again.

### Direct radar connection

1. Check power and UART logic levels for the module. Connect radar TX to adapter
   RX and share ground. For LD2420 commands also connect adapter TX to radar RX.
2. Select the **Sensor**, then **Radar UART**. Select the **Port**, or type a
   device path if it is missing from the list. Opening the list refreshes it.
3. Set **Baud** to match the firmware. The default is 256000 for LD2450 and
   115200 for LD2451 and LD2420. Some LD2420 firmware uses 256000.
4. Click **Connect**. Viewing is read-only. Changing the sensor or input
   disconnects the port. Adjusting **Range** keeps it connected.

To open a port at launch, use the Python executable from the environment above.
These examples use an Arduino on Windows and direct connections on Linux.
Replace the port names with your own.

```powershell
.\.venv\Scripts\python.exe tools/radar_viewer/viewer.py --model LD2450 --port COM4
```

```sh
.venv/bin/python tools/radar_viewer/viewer.py --model LD2451 --direct --port /dev/ttyUSB0
.venv/bin/python tools/radar_viewer/viewer.py --model LD2420 --direct --port /dev/ttyUSB1 --baud 256000
```

### Check the input format

If the port opens but the display stays empty, inspect a line in a serial
monitor. Close the monitor again before reconnecting the viewer.

| What arrives on the port | What to select |
| --- | --- |
| `T:0:x=-3000:y=+4000:v=-125:d=5000:l=-37:valid=1` | Arduino and LD2450 for this example. LD2451 uses the same fields with different units. |
| `Slot 0 …` or `Vehicles: …` | These are PlatformIO summaries. Upload the [Arduino sketch](arduino/setup.md#installation) to plot tracking or vehicle data. |
| `Gates:` followed by 16 numbers | Arduino and LD2420. Open Studio to see the gate chart. |
| A raw module connected to a USB-to-UART adapter | Radar UART and the matching sensor. Binary frames may look unreadable in a text monitor. |

### Reading the display

Slot numbers can change across frames. The Arduino examples print valid slots
separately. The viewer hides each slot after 1.6 seconds without a fresh reading,
even if the connection stays open. A complete raw tracking or vehicle report
replaces all slots immediately. For example, a valid empty
LD2451 report clears vehicles. Silence can also indicate a disconnected cable.
Check the connection status before interpreting an empty scene.

## LD2420 Studio

Run `python tools/radar_viewer/viewer.py --studio` on Windows or
`python3 tools/radar_viewer/viewer.py --studio` on Linux for a simulated session.
For live work, select **LD2420** in the viewer and click **LD2420 studio**.
Both windows share the same connection.

### Inspect a profile or read the radar

![Studio settings with the trigger and hold thresholds for each gate](../tools/radar_viewer/settings.png)

**Open XML** loads a Hi-Link AppConfig into the editor. The [example profile](../tools/radar_viewer/ld2420-example.xml)
specifies 256000 baud, gates 0–12 and a 30 s delay. **Use baud** copies that rate
to the disconnected Radar UART controls. **Save XML** writes the profile to disk.
Imported paths are retained as metadata and never opened automatically.
Check them before sharing a profile.

**Only a direct Radar UART connection can write settings.** Check the
[application parameter map](../PROTOCOLS.md#ld2420) before changing a module.

1. Open **Settings** and click **Read sensor**. This replaces the 35 radar
   parameters in the editor. Save that readout to a separate XML file
   before editing or importing another profile.
2. Edit the values or open a saved profile. The table shows each gate's nominal
   offset in 0.70 m steps, trigger and hold thresholds and available energy.
3. Select **Write changes** and review the confirmation. Studio checks the
   device, sends only changed values and verifies readback. A failure can leave
   earlier writes applied. Read the device again before retrying.

Studio expects protocol version 2 and parameter IDs 00, 01, 04, 10–1F and 20–2F
in hexadecimal. XML allows delays up to 65535, while UART writes accept 0–255 s.
Frame counts and baud are profile fields only. Other XML sections are preserved.

### Live energy, scan and replay

**Live energy** compares all 16 readings with the editor's thresholds. Use the
linear scale to compare peaks or the logarithmic scale to see quieter gates.
**Freeze graph** pauses the plot. The XML display limit uses the DataProcess
peak value. See the [example threshold chart](reports.md#ld2420).

![Live gate readings with trigger and hold markers](../tools/radar_viewer/energy.png)

If only presence and range arrive, the module may be in status mode.
**Energy mode** and **Status mode** send commands after confirmation on a
direct connection. The selection may persist. In Arduino mode the sketch can
forward gate readings only when the sensor already sends energy frames.

**Noise scan** measures the background in an empty area. Choose the first gate,
last gate and duration, then click **Start scan**. One frame contains every
gate, so the selected interval is sampled simultaneously. The graph compares
mean and peak energy. A scan is limited to 100,000 samples or 3600 seconds.

![Mean and peak energy for gates 2 through 13](../tools/radar_viewer/scan.png)

**Save CSV** exports elapsed seconds, source and the selected gate columns.
Choose **View scan** to inspect the last recording, or **Open CSV** in
**Replay** to load a Studio file. Select a gate, play or pause, hover for
values and click to seek. Demo files are marked as simulated. The viewer
cannot import the vendor's proprietary recording folders.

![Replay showing a selected gate and playback cursor](../tools/radar_viewer/replay.png)

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| Tk is missing | Enable Tcl/Tk in the Windows Python installer. On Debian or Ubuntu run `sudo apt install python3-tk python3-venv`. |
| No serial ports or a missing `serial` module | Run the viewer with the same virtual environment that installed pySerial. |
| Port busy or access denied | Close other serial tools. On Linux, check device permissions and serial group membership. Run the viewer as your regular user. |
| Connected but waiting for data | Check the model, input format, baud and [wiring](arduino/setup.md#wiring). Try Demo to check the display separately. |
| Settings unavailable | Use LD2420 with Radar UART, connect both UART lines and read the module before editing. |

For local checks and source files, see the [viewer development notes](../tools/radar_viewer/README.md#tests).
