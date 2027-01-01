# LD2451 Bluetooth and UART bench results

Tested on one LD2451 with firmware **V1.13.25070114**, HLK-LD245X [1.0.2](https://github.com/Fiooodooor/HLK-LD245X/tree/be76346), Windows, a CH340 USB–UART adapter and a BLE scanner. This investigation covers [issue #33](https://github.com/Fiooodooor/HLK-LD245X/issues/33).

## Reproduce the Bluetooth test

1. Connect radar TX to MCU RX, radar RX to MCU TX and a common ground. Check the supply, logic levels and board pins in [LD2451Bluetooth](../../../examples/LD2451Bluetooth/LD2451Bluetooth.ino). Use a separate bidirectional console, for example on a Mega or ESP32. The ESP8266's TX-only Serial1 is unsuitable.
2. Open the serial monitor at 115200 baud. Disconnect existing BLE clients and confirm fresh advertisements from the module with a BLE scanner.
3. Send `0` once. This changes a persistent setting and restarts the **radar**. Check for both A4 and A3 acknowledgements. Wait for boot, then scan for at least 30 seconds. A remembered pairing entry can remain visible.
4. Send `1` once to restore Bluetooth. After boot, check advertisements and a new connection. If a command times out, check UART and BLE before trying again. A lost acknowledgement can leave the actual state unknown.

The sketch uses the ordinary configuration entry parameter `01 00`. It never changes Bluetooth automatically at startup. The [Hi-Link V1.03 protocol](https://h.hlktech.com/download/HLK-LD2451-24G/1/LD2451%20%E4%B8%B2%E5%8F%A3%E9%80%9A%E4%BF%A1%E5%8D%8F%E8%AE%AE%20V1.03.pdf) documents FF, FE and A3. It omits A4 and A5 for LD2451. Firmware support may vary.

## Results

| Command order | UART | BLE after the sequence |
| --- | --- | --- |
| FF (01) → A4 off → FE | All three acknowledged | Advertising and a new GATT connection |
| FF (02) → A4 off → FE | All three acknowledged | Advertising and a new GATT connection |
| FF (01) → A4 off → FE → A3 | No successful A3 acknowledgement | Advertising and a new GATT connection |
| FF (01) → A4 off → A3 | A4 and A3 acknowledged, reports resumed | No advertisements in 30 s |
| FF (01) → A4 on → A3 | A4 and A3 acknowledged, reports resumed | Advertising and a new GATT connection |

A3 sent outside a session also failed to return a valid ACK in three controls with delays of 80, 350 and 1250 ms after FE. If FE has already closed the session, a fresh FF followed by A3 worked. That two-session test stopped advertising after either OFF variant. After ON with FE, advertising stayed absent for 20 seconds and resumed after FF → A3.

Both entry values returned `FF 01 00 00 01 00 00 00`. The successful A4, FE and A3 payloads were `A4 01 00 00`, `FE 01 00 00` and `A3 01 00 00`. The alternative value comes from [Hi-Link's enable example](https://ask.hlktech.com/question/276895.html). The [Arduino Forum sketch](https://forum.arduino.cc/t/using-hlk-ld2451-radar-for-speed-measurment/1328105/57) re-enables Bluetooth before closing the session.

The scanner matched the address read via A5. A fresh GATT discovery found three services and five characteristics. Absence of advertisements only describes the scan window. Power consumption, RF silence and persistence across a physical power cycle were not measured.

## All ten documented commands

The host ran the library's C++ driver with a serial adapter backed by pySerial. The harness compared transmitted frames to expected bytes, checked ACK framing, length, command and status, and compared decoded settings with the replies. The Arduino sketch was tested separately by compilation and a simulated UART.

| Commands | Physical checks |
| --- | --- |
| FF, FE | Enter and leave configuration. Protocol 1, advertised command buffer 0. |
| 02, 12 | [17 detection settings](detection.csv) matched on readback. Limits include 10 and 255 m, all three directions, 0 and 120 km/h, 0 and 255 seconds. |
| 03, 13 | [All 70 sensitivity pairs](sensitivity.csv) matched. Hits 1–10, SNR 0 or 3–8, both reserved bytes zero. |
| A0 | Firmware type 0x2451, 12-byte ACK payload including command and status. |
| A1 | [All eight baud rates](baud.csv). After each A3, reports resumed at the selected rate and firmware and settings were read back. |
| A2 | First verified that 50 m, both directions, 5 km/h, 2 s, 5 hits and SNR 6 survived A3. Factory reset followed by A3 restored `64 01 01 01` and `02 00 00 00`. |
| A3 | Confirmed restarts in configuration mode by changes to baud rate or BLE and resumption of UART reports. |

The module finished at 115200 8N1 with the original readable settings, advertising and working GATT. A factory reset can clear settings that the protocol cannot read back. The example never sends A1 or A2.

Readback verifies storage. No controlled vehicle pass was available to measure physical range, speed, direction, alarm timing or sensitivity. The 255 m field maximum exceeds the rated 100 m range. The Chinese report table and worked example disagree on direction. The driver follows the example and the English table and preserves the raw byte. See [protocol notes](../../../PROTOCOLS.md).

## Evidence and limits

- [Command totals](commands.csv) and [time-ordered trace](wire.log) cover 571 attempts including retries and deliberate negative tests. Of 24 attempts without a valid ACK, four were A3 after FE and one was an inconclusive A3 during configuration. The harness retried the other 19 failures successfully. The library does not automatically retry those operations.
- In a [separate read-only run](followup.log), 25/25 A0 probes at 70 ms spacing and 24/25 at 200 ms spacing succeeded. The failed probe yielded no bytes to the driver and none in the next 250 ms. These samples do not establish the cause or an optimal interval.
- The trace uses elapsed seconds and omits the MAC. Each UART row shows baud, outgoing command and parameters, result, ACK payload and elapsed milliseconds. BLE counts are scanner callbacks. The original host log also includes idle reports, retries and verification markers.
- [Native tests](../../README.md) check both receive paths, including the actual sketch's command order on success, missing replies and rejected writes. Full range checks run on a simulated UART to avoid millions of device writes.

## UART ACK reliability test

The read-only probe sends FF (enter configuration with `01 00`), A0 (read firmware) and FE (leave configuration). It never writes settings or reboots the radar. Configuration sessions can interrupt live reports. Use a bench unit, check the supply and logic levels, and disconnect other serial clients. Connect TX to RX in both directions and share ground. Leave RTS and DTR disconnected from reset.

### Software checks

From the repository root, use a Python 3.10+ virtual environment. On Windows, activate it with `.venv\Scripts\Activate.ps1` in PowerShell.

```sh
python -m venv .venv
. .venv/bin/activate
cd test/hardware/ld2451
python -m pip install -r requirements.txt
python -m unittest -v
python baseline.py .
```

The tests check the recorded logs against `commands.csv`, exercise the scheduler, decoder and statistics with a simulated clock, and run the CLI against Linux pseudo-terminals. The three pseudo-terminal tests are skipped on other systems. CI runs only software checks.

The offline audit counts 20 attempts without a valid ACK in 567 attempts after removing the four A3 controls. Removing the 19 successful retries as well leaves 20 in 548 first attempts, including the inconclusive A3. The 547 successful responses have a median of 39 ms, p95 of 71 ms, p99 of 81 ms and maximum of 83 ms. These figures mix commands and baud rates. For A0 alone, the trace has 53 successful first attempts out of 57. The separate follow-up batches exclude the initial and final verification queries.

### Manual bench run

Stay in this directory. Identify the port and substitute its name below (for example `COM5` on Windows). The default is 115200 8N1 with no flow control. Use `--baud` to match the current radar speed. Choose a new output directory for each run.

```sh
python -m serial.tools.list_ports -v
python uart.py --port /dev/ttyUSB0 --out ../../../build/uart-pilot --blocks 5
python uart.py --port /dev/ttyUSB0 --out ../../../build/uart-long --blocks 10000 --gaps 0 20 70 100 200 --seed 2451 --note "CH340"
```

Check the pilot's FF, A0 and FE results before starting the long run. Each block shuffles all requested gaps once. The second command with a port schedules 50,000 A0 probes. A gap is the minimum time in milliseconds from the previous complete FF or A0 ACK to the next A0 write. Zero adds no deliberate wait. Latency spans the host write start to the read containing the ACK footer. USB buffering and host scheduling affect both measurements.

The decoder checks framing, length, command, status and the A0 model ID (0x2451). By default a complete ACK within 1000 ms counts as `on_time`. A valid ACK in the following 250 ms counts as `late`. Set `--timeout-ms` and `--late-ms` to change those windows. Otherwise the result distinguishes no bytes read (`silent`), a nonzero status (`negative_status`) and other data (`rx_no_valid_ack`).

Sessions end after 50 probes or an unresolved A0. The probe never retries a failed sample. It reads through 250 ms guards before and after FE, recording stray ACKs. A new FF is required before further probes. A missing FF or FE ACK stops the run. Press Ctrl+C once to finish the current exchange and attempt FE. Verify that reports resume after an unconfirmed close or a disconnected port.

### Results

- `run.json` records the settings, seed, host and clock reference.
- `raw.jsonl` contains timestamped hex TX and RX chunks, including idle traffic and decoder events. An `orphan_ack` may be a delayed reply. There is no transaction ID to distinguish an extremely late reply received during a subsequent identical request.
- `attempts.csv` records each completed exchange, including the previous command, actual gap, TX interval and first RX time. Use `previous` to separate probes following FF from those following A0.
- `summary.json` is refreshed after each session. It separates FF and FE from A0 and groups A0 by gap and previous command. `deadline_misses` includes late replies. `no_valid_ack` counts failures after both windows. Rates and 95% Wilson intervals are fractions. Correlated failures limit the interpretation of those intervals. Latency percentiles use valid replies including late ones and a 0.1 ms histogram.

Run `python metrics.py ../../../build/uart-long/attempts.csv` to rebuild statistics from complete rows. Exit codes for the probe are 0 for all ACKs on time, 1 for a completed run with deadline misses, 2 for a CLI or session error and 130 for an interrupted run. Keep raw captures local and review them before sharing. A silent host read alone cannot establish where the reply was lost.
