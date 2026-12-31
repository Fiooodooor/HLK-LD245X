# UART protocol coverage

Use `begin(uart)` after setting the UART speed. Call `beginConfigurationSession()` before issuing commands. Always close a successful session with `endConfigurationSession()`, including after a failed query, unless the device has restarted. A successful OPEN exposes `getProtocolVersion()` and `getCommandBufferSize()`. Zero is a possible advertised buffer size on LD2451.

All command numbers below are hexadecimal. Multi-byte integers use little-endian order. The drivers validate the response command, status and frame footer. A setter confirms the command acknowledgement. Re-read settings after a reset to verify the effective values.

## LD2450 and LD2451

The common driver stores five target slots. Compared with a three-slot build using the same target fields, this costs two extra `RadarTarget` objects per driver (32 bytes on Arduino Mega). LD2450 still exposes three slots and LD2420 exposes one. Size application arrays using the model constants and rebuild both the library and sketch after upgrading.

The command sets follow Hi-Link's [LD2450 V1.03](https://r0.hlktech.com/download/HLK-LD2450-24G/1/LD2450%20%E4%B8%B2%E5%8F%A3%E9%80%9A%E4%BF%A1%E5%8D%8F%E8%AE%AE%20V1.03.pdf) and [LD2451 V1.03](https://h.hlktech.com/download/HLK-LD2451-24G/1/LD2451%20%E4%B8%B2%E5%8F%A3%E9%80%9A%E4%BF%A1%E5%8D%8F%E8%AE%AE%20V1.03.pdf).

| Model | Commands | API |
| --- | --- | --- |
| Both | FF, FE | `beginConfigurationSession`, `endConfigurationSession` |
| Both | A0 | `queryFirmwareVersion`, `getFirmwareType`, `getFirmwareString` |
| Both | A1, A2, A3 | `setSerialPortBaudRate`, `restoreFactorySetting`, `rebootModule` |
| LD2450 | 80, 90, 91 | `setSingleTargetTracking`, `setMultiTargetTracking`, `queryTargetTrackingMode`, `getTargetTrackingMode` |
| LD2450 | A4, A5 | `setBluetoothEnabled`, `queryMacAddress`, `getMacAddressString` |
| LD2450 | C1, C2 | `queryZoneFilter`, `setZoneFilter`, `getZoneFilteringMode`, `getZone(index, out)`, `getZoneFilter` |
| LD2451 | 02, 12 | `setDetection`, `queryDetection` |
| LD2451 | 03, 13 | `setSensitivity`, `querySensitivity` |

Baud changes take effect after restart. A4 and A5 are only specified for LD2450. The inherited helpers are still callable on LD2451 for compatibility, but support depends on firmware.

LD2450 reports three slots. Positions and resolution are in mm and speed is in cm/s. Live reports use bit 15 for positive magnitude. Zones use signed two's complement in mm, with indexes 0 through 2. For A4 and A5 the driver follows the example bytes, including `01 00` to enable Bluetooth and a six-byte MAC.

### LD2451 Bluetooth on firmware V1.13.25070114

Use the [interactive Bluetooth sketch](examples/LD2451Bluetooth/LD2451Bluetooth.ino) with both UART lines connected. On the [tested LD2451](test/hardware/ld2451/README.md), call `beginConfigurationSession()`, then `setBluetoothEnabled(false)`, then **`rebootModule()` before closing the session**. Check each return value. A successful reboot ends the session. If the setter fails, close with `endConfigurationSession()` and check the radar before retrying. To restore Bluetooth, use `true` in the same sequence.

An A4 acknowledgement alone left BLE active on this unit. Sending A3 after FE produced no valid reboot acknowledgement. If you already closed the session, open a fresh one before sending A3. Verify with a new BLE scan after boot.

### LD2451 example

With an initialized `LD2451 radar`, the following reads the current settings without changing them.

```cpp fragment=LD2451
LD2451::Detection detection{};
LD2451::Sensitivity sensitivity{};
if (radar.beginConfigurationSession()) {
    bool gotDetection = radar.queryDetection(detection);
    bool gotSensitivity = radar.querySensitivity(sensitivity);
    bool closed = radar.endConfigurationSession();
    if (gotDetection && gotSensitivity && closed) {
        Serial.println(detection.maxDistanceM);
        Serial.println(sensitivity.consecutiveHits);
    }
}
```

- `setDetection({100, LD2451::Direction::Approaching, 5, 2})` selects 100 m, approaching vehicles, at least 5 km/h and a 2 s absence delay. The wire fields accept 10 through 255 m, Away/Approaching/Both, 0 through 120 km/h and 0 through 255 s. The encoding range does not guarantee detection beyond the rated 100 m.
- `setSensitivity({2, 8})` requires two consecutive hits. Valid counts are 1 through 10. Level 0 selects the firmware default. Levels 3 through 8 reduce sensitivity as the number increases.
- After `update()`, read `hasApproachAlarm()` and `getReportedTargetCount()`. The normal API caches up to five vehicles, matching [Hi-Link's selection guide](https://www.hlktech.com/en/NewsInfo-276.html). Register `onTarget(handler, context)` for every record, in wire order, up to 102 records in the 512-byte payload. The handler takes `(const RadarTarget&, void*)`. Copy the record before returning and avoid calling back into the same driver.
- Since 1.0.2, a zero-byte LD2451 data payload with a complete matching footer is an accepted no-target report: `update()` succeeds, the reported count becomes zero, the approach alarm clears and cached targets are invalidated. An absent or malformed frame does not clear the last accepted report. Explicit zero-count reports remain supported.
- Distance is in m, angle in degrees and speed in km/h. The English table and worked example use direction byte 0 for approach (positive speed) and 1 for departure (negative speed). A translated table reverses these labels. `directionByte` preserves the raw field even at zero speed. Configuration direction codes are separate.
- A0 requires all 12 payload bytes including command and status. The V1.03 example prints a length of 11 beside 12 bytes. A truncated version is rejected.

## LD2420

The [serial protocol and output tables](https://manuals.plus/m/928911fd0d1fb10e1e7b4f3e57e6cdee2371a2f5e215aed87574b412336fc75e) describe the application firmware. The Hi-Link command worksheet V2.2 also lists optional factory and system commands. Verify the firmware before using them. Some versions use 256000 baud instead of 115200.

| Commands | API and response |
| --- | --- |
| FF, FE | Open twice with a drain between replies, then close when finished |
| 00, 68 | `queryFirmwareVersion()` and `getFirmwareString()`. `rebootModule()` confirms the UART write only, as the restart example has no ACK |
| 01, 02 | `writeRegister` takes address/value pairs. `readRegister` returns 16-bit values |
| 07, 08 | `setABDParameter` and `queryABDParameter` take a 16-bit ID and a 32-bit value. Batch APIs are `configureABDParameters` and `readABDParameters` |
| 11 | `querySerialNumber`, `getModuleId` and `getSerialNumber` |
| 12, 13 | `setOutputMode`, `queryOutputMode`, `setSystemParameter`, `querySystemParameter`, `configureSystemParameters` and `readSystemParameters` |
| 24, 25, 26 | `enterFactoryTestMode`, `getFactoryInfo`, `exitFactoryTestMode`, `sendFactoryTestResults` |
| 60 through A0 | `sendCustomCommand` and `readExtension` for standard status replies with optional data. Both 01xx and 10xx ACK words are recognized |
| 30 | V2.2 mentions saturation detection only in its change log. `readExtension` allows raw requests for firmware with a known payload and standard status. The payload and interpretation are unverified |

Use `setOutputMode(LD2420::OutputMode::Energy)` during configuration, then close the session. In status mode, `update()` reads ON, OFF and Range lines. In energy mode it reads presence and distance in cm plus 16 little-endian gate energies. Call `getGateEnergy(index, value)` with indexes 0 through 15. A valid status line invalidates the energy cache.

For DebugMap mode, call `readDebugMap(samples, LD2420::MapPoints)` with storage for 320 unsigned 32-bit samples. The buffer takes 1280 bytes. The driver streams the 20 by 16 map in wire order and checks the footer. Use the buffer only when the call returns true.

The application protocol assigns 00/01 to the first and last gates, 04 to the delay, 10 through 1F to trigger thresholds and 20 through 2F to hold thresholds. Other firmware can assign different IDs. Batch reads take two bytes per ID and return four bytes per value. Batch writes take six bytes per record. Large operations use multiple requests based on the OPEN buffer size (64 bytes before negotiation). A later failure may leave earlier batches applied. Verify readback before retrying.

[Native tests](test/README.md) use synthetic UART fixtures. Hardware validation should compare the reported firmware, direction, output mode and configuration readback on each device.
