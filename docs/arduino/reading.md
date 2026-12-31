[Documentation](../README.md) / Arduino

# Read targets in an Arduino sketch

## Serial Monitor output

Open the [matching example](setup.md#installation) at 115200 baud. The
following lines illustrate what to look for once the sensor reports a target.

- **LD2450** prints one line per valid slot. In
  `T:0:x=-3000:y=+4000:v=-125:d=5000:l=-37:valid=1`, slot 0 is 5 m away
  and 37° left of centre. Position and distance use millimetres, speed uses
  cm/s and the lowercase `l` field is the bearing in degrees.
  [See this position on the plot](../reports.md#ld2450).
- **LD2451** uses the same slot format with distance in metres and speed in
  km/h. The sketch also prints `Approaching vehicle` when the alarm is set.
  The cache holds five vehicles. To process every record, register an
  [onTarget callback](../../PROTOCOLS.md#ld2451-example).
- **LD2420** prints `OFF` or a line such as `ON, distance (cm) = 300`.
  Presence may arrive before the first range reading. In energy mode a
  `Gates:` line lists [16 readings](../reports.md#ld2420) in gate order.

The tracking and vehicle sketches print valid slots only. A silent monitor
can mean an empty scene. See [troubleshooting](debugging.md) to check reception.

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

Use `target.format()` for the text above or `target.toJson()` for a JSON object.
Pass `false` to either method to include an invalid target. The buffer overloads
return −1 if the result will not fit. On success, `toJsonArray()` includes the
trailing NUL in its returned length. For LD2450 zones, `getZoneFilter()` returns
a JSON object with `ZoneFiltering`, `z0`, `z1` and `z2` keys.

To plot the sketches' console output, close Serial Monitor and choose
**Arduino** in the [Python viewer](../../tools/radar_viewer/README.md#live-connection).
