[Visual guide](README.md) / Configuration

# Configuration sessions

For commands, wire both UART directions and share ground. Keep the console
on a separate port. Start with a read-only query to confirm the model, baud
and response format. Command numbers on this page are hexadecimal.

## Read the firmware on LD2450 or LD2451

```mermaid
sequenceDiagram
    participant App as Sketch
    participant C as C++ driver
    participant R as Radar
    App->>C: beginConfigurationSession()
    C->>R: FF 00 01 00
    R-->>C: FF 01, status, protocol, buffer size
    alt Valid OPEN
        App->>C: queryFirmwareVersion()
        C->>R: A0 00
        R-->>C: A0 01, status and version data
        C-->>App: Query result
        App->>C: endConfigurationSession()
        C->>R: FE 00
        R-->>C: FE 01 and status
        C-->>App: Close result
    else Failed OPEN
        C-->>App: Stop before sending the query
    end
```

The arrows show command and payload bytes. For example, the complete OPEN
request from the [UART fixture](../test/test_driver.cpp) is

```text
FD FC FB FA   04 00   FF 00   01 00   04 03 02 01
header        length  command value   footer
```

The length covers command and value. The driver checks the reply framing,
command and status. A successful OPEN may advertise a zero buffer size on
LD2451. An A0 reply must include the full 12-byte payload.

With an initialized `LD2450` or `LD2451` object named `radar`, check the query
and close independently so a failed query still gets a close attempt.

```cpp
if (radar.beginConfigurationSession()) {
    const bool queried = radar.queryFirmwareVersion();
    const bool closed = radar.endConfigurationSession();
    if (queried && closed) {
        Serial.println(radar.getFirmwareString());
    }
}
```

## LD2451 bench results

![Command attempts for one LD2451, with 547 valid acknowledgements and 24 attempts without a valid reply](assets/ld2451-acks.svg)

The [bench log](../test/hardware/ld2451/README.md) covers one module with
firmware **V1.13.25070114**. The [command totals](../test/hardware/ld2451/commands.csv)
include retries and deliberate negative tests. Four of the five A3 attempts
without a valid ACK followed a closed session. These counts cannot predict a
field failure rate or measure vehicle detection accuracy.

### Why check the effect after an ACK?

On that unit, A4 acknowledged a request to disable Bluetooth even when the
radar continued advertising. Both OPEN parameters tested showed this behavior
when followed by A4 and FE. The [interactive sketch](../examples/LD2451Bluetooth/LD2451Bluetooth.ino)
uses the following order for a deliberate, persistent change.

```mermaid
flowchart TD
    O["Open session with FF"] -->|Success| W["A4 requests Bluetooth off or on"]
    O -->|Failure| S["Stop and inspect UART"]
    W -->|ACK| R["A3 reboots inside the open session"]
    W -->|Failed| C["Attempt FE and check actual state"]
    R -->|ACK| B["Wait for reports to resume"]
    R -->|No valid ACK| U["State unknown, check UART and BLE before retry"]
    B --> V["Run a fresh BLE scan"]
```

A successful reboot ends the session. Sending FE first prevented a valid A3
reply in the bench controls. A4 on LD2451 depends on firmware. The scan only
establishes what the scanner observed during that window.

## LD2420 Studio

LD2420 uses its own commands. The C++ driver sends OPEN twice with a drain
between replies. The [Python studio](../tools/radar_viewer/README.md#inspect-a-profile-or-read-the-radar)
has a separate implementation and checks firmware compatibility before writing.

```mermaid
flowchart TD
    R["Read sensor over direct UART"] --> S["Save original values to XML"]
    S --> E["Edit thresholds or import a profile"]
    E --> W{"Confirm write?"}
    W -->|No| L["Keep edits local"]
    W -->|Yes| P["Compare with sensor"]
    P --> D["Send changed parameters"]
    D --> V{"Readback matches?"}
    V -->|Yes| A["Verified settings"]
    V -->|No or interrupted| F["Re-read before retry"]
```

Opening an XML file only changes the editor. A batch write can partially
succeed. Read the device again before deciding what remains to be written.
See the [command and parameter reference](../PROTOCOLS.md#ld2420) for IDs
and firmware limits.
