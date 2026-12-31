[Visual guide](README.md) / Reports

# Read a radar report

Check `update()` first, then inspect the valid slots. A slot number is local to
a report. It does not identify a person or vehicle across frames.

| Model | Example baud | Distance `d` | Speed `v` | Cached slots |
| --- | ---: | --- | --- | ---: |
| [LD2450](#ld2450) | 256000 | mm | cm/s | 3 |
| [LD2451](#ld2451) | 115200 | m | km/h | 5 |
| [LD2420](#ld2420) | 115200 or 256000 | cm | unavailable | 1 |

## LD2450

A tracking frame contains the fixed header `AA FF 03 00`, three eight-byte
slots and the footer `55 CC`. Each slot carries X, Y, radial speed and resolution.
Even with one person present the radar sends all three slots. The driver treats
a slot as valid when its resolution is greater than zero.

![LD2450 example with the target three metres left and four metres forward, five metres from the radar](assets/ld2450-position.svg)

The [PlatformIO example](platformio.md#run-a-project-on-esp32) uses X = −3000 mm,
Y = 4000 mm and speed = −125 cm/s. The plot converts position to metres.
The range is `sqrt(3² + 4²) = 5 m`. Forward is +Y, so the default calculation
uses `atan2(x, y)` and rounds the bearing to −37°. The viewer shows −1.25 m/s.
The optional integer approximation can produce a different angle.

**Two encodings for the same coordinate.** In live reports, bit 15 marks a
positive magnitude. Commands C1 and C2 encode zone corners using signed
two's complement. The little-endian bytes below come from the
[zone tests](../test/test_ld2450_zones.cpp).

| Value | Live position | Zone coordinate |
| --- | --- | --- |
| −1025 mm | `01 04` | `FF FB` |
| +1025 mm | `01 84` | `01 04` |

## LD2451

A vehicle frame starts with `F4 F3 F2 F1`, then a little-endian payload length,
payload and `F8 F7 F6 F5`. A populated payload starts with count and alarm,
followed by five bytes per vehicle.

The [driver test](../test/test_driver.cpp) repeats the record `8A 28 00 3C 15`.
Subtracting 128 from the first byte gives +10°. The other fields give 40 m,
direction 0, speed 60 km/h and SNR 21. The driver maps direction 0 to approach
(positive speed) and 1 to departure (negative speed). Check `directionByte`
at zero speed. Configuration direction codes have their own mapping.

```mermaid
flowchart TD
    A["LD2451 report"] --> B{"Complete frame and valid fields?"}
    B -->|No| C["Keep previous cache and look for another frame"]
    B -->|Yes| D{"Payload length"}
    D -->|Zero| E["Clear alarm, count and slots"]
    D -->|Two or more bytes| F["Read count and alarm"]
    F --> G["For each record, cache if among first five and notify handler"]
    G --> H["Clear unused slots"]
    H --> I["update() succeeds"]
    E --> I
```

The parser invokes the handler as each record is decoded. Inspect the final
cache **after** `update()` returns. In the synthetic 26-record test,
`getReportedTargetCount()` returns 26, `getNrValidTargets()` returns 5 and
`onTarget` receives 26 callbacks. Copy any record you need before returning
from the callback. Avoid re-entering the same driver.

A complete `F4 F3 F2 F1 00 00 F8 F7 F6 F5` is a valid idle report. It clears
stale vehicles immediately. An explicit two-byte payload of `00 00` also
reports zero vehicles and no alarm. Silence alone cannot establish that the road
is empty. See [command results on one LD2451](configuration.md#ld2451-bench-results)
for a separate hardware test.

## LD2420

This experimental driver reports presence and range without a bearing. Choose
the reader that matches the module's output mode.

```mermaid
flowchart TD
    M{"LD2420 output"} -->|Status| S["update() reads a line"]
    S --> A["ON marks presence, Range updates cm, OFF clears"]
    A --> C["Invalidate gate readings"]
    M -->|Energy| E["update() reads a 35-byte payload"]
    E --> G["Presence, range and 16 gate readings"]
    M -->|DebugMap| D["readDebugMap() with caller storage"]
    D --> B["Check footer before using 320 samples"]
```

- **Status** accepts a decimal `Range` line only when presence is already valid.
  A fresh `ON` need not include a new distance.
- **Energy** contains one presence byte, two range bytes and sixteen 16-bit
  readings. Use `getGateEnergy(index, value)` for indexes 0 through 15.
  Check its return value even when there is a valid target.
- **DebugMap** needs 1280 bytes for 320 unsigned 32-bit samples. Calling
  `update()` consumes a map without returning its samples. Call
  `readDebugMap()` instead when capturing maps.

![LD2420 thresholds by gate on a logarithmic scale, with gates 13 to 15 outside the configured range](assets/ld2420-gates.svg)

The curves show **settings** from the [bundled XML profile](../tools/radar_viewer/ld2420-example.xml).
At gate 6, the trigger threshold is 400 and the hold threshold is 200.
The logarithmic scale keeps both near and far gates legible. The profile stores
16 pairs even though only gates 0–12 are selected. For actual readings use
[Live energy or Noise scan](../tools/radar_viewer/README.md#live-energy-scan-and-replay).
