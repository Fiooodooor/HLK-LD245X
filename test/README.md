# Testing HLK-LD245X

Run the following commands from the repository root. Native tests use C++17 and the Arduino stubs in `test/stubs`. Board builds use the real Arduino cores. Neither step requires an attached sensor.

## Native build

Use CMake 3.20 or newer with GCC, Clang or Visual Studio.

```sh
cmake -S test -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build --config Debug --parallel 2
ctest --test-dir build -C Debug --output-on-failure --no-tests=error
```

Warnings fail the build. Tests keep assertions active in optimized builds. The twelve default CTest cases cover the following behavior.

| Cases | What they check |
| --- | --- |
| `bluetooth_0`, `bluetooth_1` | LD2451Bluetooth sketch command order, idle console, negative ACKs and timeouts on both UART paths |
| `circular_buffer` | Wrapping, searches, partial operations and statistics |
| `zones` | All 65,536 signed words, exact C1/C2 bytes, cached settings, zone JSON and live tracking |
| `debug_output`, `debug_avr` | Redirection across driver files and the AVR formatting path |
| `target_integer_0`, `target_integer_1` | Both bearing calculations, invalid targets, exact sizes and short JSON buffers |
| `driver_default`, `driver_minimal` | Default settings and a build without logging, performance counters or fast math |
| `driver_ring_0`, `driver_ring_1` | Direct UART reads and a 128-byte ring, including a response larger than the ring |

The driver suite also checks 512 frame offsets, interleaved reports and acknowledgements, LD2451 detection and sensitivity commands, multi-buffer vehicle reports, valid empty LD2451 idle reports and malformed-frame state preservation in both UART paths, LD2420 gate energies and diagnostic maps, and command batching after a simulated two-step OPEN. See the [protocol guide](../PROTOCOLS.md) for the wire conventions.

## LD2451 UART reliability

The [UART test guide](hardware/ld2451/README.md#uart-ack-reliability-test) covers offline log checks and an optional read-only bench run. The Native Tests workflow checks the Python suite on Linux and Windows. Linux also runs the pySerial CLI against pseudo-terminals. No CI job requires a physical radar.

## LD2451 command ranges

See the [physical bench results](hardware/ld2451/README.md) for the recorded device tests. Run the optional full sweep on a simulated UART in an optimized build.

```sh
cmake -S test -B build/ranges -DCMAKE_BUILD_TYPE=Release -DLD2451_EXHAUSTIVE=ON
cmake --build build/ranges --config Release --target ranges_0 ranges_1 --parallel 2
ctest --test-dir build/ranges -C Release -R '^ranges_' --output-on-failure --no-tests=error
```

Each UART path checks all 22,860,288 valid detection combinations, 398 invalid single fields, 65,536 sensitivity pairs, both reserved bytes, all 256 baud indexes and five reply failures for each of 12 commands.

## Sanitizers and lint

On Linux with Clang, use a separate build directory for AddressSanitizer and UndefinedBehaviorSanitizer.

```sh
cmake -S test -B build/sanitize -DCMAKE_CXX_COMPILER=clang++ -DLD245X_SANITIZE=ON
cmake --build build/sanitize --parallel 2
ctest --test-dir build/sanitize --output-on-failure
clang-tidy src/*.cpp -- -std=c++17 -DARDUINO=100 -DFORCE_HARDWARE_SERIAL -Itest/stubs
arduino-lint --project-type library --compliance specification --library-manager update
go run github.com/rhysd/actionlint/cmd/actionlint@v1.7.10
```

## Arduino builds

Install Arduino CLI and the board packages listed in [the Arduino workflow](../.github/workflows/arduino-compile.yml). For a single Mega build, run the following commands.

```sh
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli compile --fqbn arduino:avr:mega --library . --warnings more examples/LD2450
```

CI builds LD2420, LD2450 and LD2451 on Arduino Mega, ESP32, XIAO ESP32-C3 and ESP8266. For hardware verification, record the board, sensor firmware, UART settings and library revision. Confirm detection and disappearance, then check configuration readback. Add sanitized byte fixtures for any protocol fixes.

## Automated checks

Pull requests and pushes to `main` run native tests, Arduino builds, lint and CodeQL. GitHub's default CodeQL setup publishes code scanning alerts. A separate weekly and per-change check runs extended queries on GitHub Actions and native builds with both RX modes. It checks SARIF reports on the runner and fails on missing reports or findings. Look for rule IDs and locations in the job log. Dependabot checks pinned GitHub Actions weekly.
