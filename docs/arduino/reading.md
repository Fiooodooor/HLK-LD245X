[Documentation](../README.md) / Arduino

# Read targets in an Arduino sketch

## Serial Monitor output

Upload the [matching example](setup.md#installation) and open Serial Monitor
at **115200 baud**. That speed belongs to the console. The radar has a separate
UART. The examples below show how to read the console after startup.

- **LD2450** prints one line per valid slot. In
  `T:0:x=-3000:y=+4000:v=-125:d=5000:l=-37:valid=1`, slot 0 is 5 m away
  and 37° left of centre. Position and distance use millimetres, speed uses
  cm/s and the lowercase `l` field is the bearing in degrees.
  [See this position on the plot](../reports.md#ld2450).
- **LD2451** uses the same slot format with distance in metres and speed in
  km/h. For example, `T:0:x=+39:y=+7:v=+60:d=40:l=10:valid=1` describes
  a vehicle 40 m away approaching at 60 km/h, with a bearing of +10°.
  The sketch prints `Approaching vehicle` when the radar sets its alarm.
  The cache holds five vehicles. To process every record, register an
  [onTarget callback](../../extras/platformio/LD2451/src/main.cpp).
- **LD2420** prints `OFF` or a line such as `ON, distance (cm) = 300`.
  Presence may arrive before the first range reading. In energy mode a
  `Gates:` line lists [16 readings](../reports.md#ld2420) in gate order.

The tracking and vehicle sketches print valid slots only. A silent monitor
can mean an empty scene. [Check for fresh reports](debugging.md#check-for-fresh-reports)
to tell an empty scene from a timeout.

## Read-only LD2450 sketch

On an Arduino Mega 2560, connect radar TX to RX1 (19) and share ground.
Follow the [power and signal checks](setup.md#wiring). Leave radar RX
disconnected. Paste this example into a new sketch. It reads the current
tracking mode's reports without sending configuration commands.

```cpp
#include <Arduino.h>
#include <HLK-LD245X.h>
using namespace esphome::ld245x;

LD2450 radar;

void setup() {
  Serial.begin(115200);
  Serial1.begin(LD2450_SERIAL_SPEED);
  radar.begin(Serial1, false);
}

void loop() {
  if (!radar.update()) return;
  for (uint8_t i = 0; i < radar.getSensorSupportedTargetCount(); ++i) {
    const auto target = radar.getTarget(i);
    if (target.isValid()) Serial.println(target.format());
  }
}
```

`update()` returns true for a complete report, including one with no targets. A failed read leaves the previous report available. `getNrValidTargets()` counts detections. Slot IDs can have gaps, so scan all supported slots and check `isValid()`.

## Format data for another application

To send JSON, replace the print line in the example with
`if (target.isValid()) Serial.println(target.toJson());`. For the LD2450
example above, a resolution of 64 mm gives this object.

```json
{
  "id": 0, "x": -3000, "y": 4000, "velocity": -125, "distance": 5000,
  "angle": -37, "resolution": 64, "snr": 0, "valid": true
}
```

Each object uses the [units of the selected model](../reports.md).
`format(false)` and `toJson(false)` also serialize invalid slots if you remove
the `isValid()` check. The buffer overloads return −1 if the result will not fit.
On success, `toJsonArray()` includes the trailing NUL in its returned length.
For LD2450 zones, `getZoneFilter()` returns
a JSON object with `ZoneFiltering`, `z0`, `z1` and `z2` keys.

For the viewer, keep the original `target.format()` output. Close Serial Monitor and choose
**Arduino** in the [Python viewer](../radar-viewer.md#arduino-connection).
