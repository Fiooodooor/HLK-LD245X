[Documentation](../README.md) / Arduino

# Troubleshooting and tuning

| Symptom | First check |
| --- | --- |
| No startup messages | Confirm the console port and 115200 baud. On ESP8266, use the [separate log receiver](setup.md#wiring). |
| Startup text but no detections | Check power, common ground, radar TX to board RX, the model and the radar baud rate. Try moving in front of an LD2450. |
| Reports work but configuration fails | Check board TX to radar RX and [command support](../../PROTOCOLS.md) for your firmware. |
| Port busy | Close other serial tools before opening the viewer, uploading or starting Serial Monitor. |
| Old targets after a disconnect | Track the time of the last successful `update()`. A timeout leaves the previous report available. |

## Redirect debug output

Library logs go to `Serial`. To redirect them, initialize another Arduino `Print` destination before starting the radar. For example, on a Mega with the radar on `Serial1`, use `Serial2` for logs.

```cpp
Serial2.begin(115200);
esphome::ld245x::Debug::setOutput(Serial2);
```

This applies to all radar instances. Keep the destination alive until you switch outputs. Use `Debug::setOutput(Serial)` to restore the default. Direct `Serial.print()` calls still use `Serial`.

## Buffer and timing

Poll often and access each driver from one task at a time. The default receive ring adds 2048 bytes per instance. On small boards, check RAM use after compiling. For an example of a project-wide build flag, see [PlatformIO](../platformio.md#buffer-size).

Apply the same flags to the sketch and library sources. A sketch-only definition can change the object layout. See [LD245X_Config.h](../../src/LD245X_Config.h) for the defaults.

- `LD245X_USE_CIRCULAR_BUFFER=0` selects the stream parser.
- `LD245X_USE_FAST_MATH=1` uses `hypotf`. With fast math enabled, `LD245X_USE_INTEGER_MATH=1` approximates the bearing. Distance still uses floating point.
- `LD245X_ENABLE_PERFORMANCE_STATS=1` enables counters with the ring buffer. They cannot detect bytes lost in the hardware UART.

With the ring and statistics enabled, sample these counters on your driver instance.

```cpp
uint32_t bytesReceived = radar.getBytesReceived();
uint32_t framesProcessed = radar.getFramesProcessed();
uint32_t bufferOverruns = radar.getBufferOverruns();
uint32_t syncLosses = radar.getSyncLosses();
size_t bufferUsage = radar.getRxBufferUsage();
size_t bufferCapacity = radar.getRxBufferCapacity();
radar.resetPerformanceStats();
```
