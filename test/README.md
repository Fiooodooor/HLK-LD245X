# Testing HLK-LD245X

Run the following commands from the repository root. Native tests use C++17 and the Arduino stubs in `test/stubs`. Board builds use the real Arduino cores. Neither step requires an attached sensor.

## Documentation checks

Run the [documentation workflow](../.github/workflows/documentation.yml) locally
from the repository root on Linux. Use Git, Node.js 24 with npm, Python 3.10+,
a C++17 compiler (`c++`), Arduino CLI 1.3.1 and Google Chrome or Chromium. No board or sensor is required.

```sh
npm ci --prefix test/docs --ignore-scripts --no-audit --no-fund
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.7
export CHROME_PATH="$(command -v google-chrome || command -v chromium)"
npm test --prefix test/docs
```

Set `CHROME_PATH` to the browser executable if it is elsewhere. After setup,
repeat just the last command. Stage new files with `git add` first. The tests
read working copies of Git-tracked files, including uncommitted edits.

- Markdown links, images and HTML references are checked against the checkout.
  The same applies to this project's GitHub `blob/main`, `tree/main` and raw
  URLs. Other refs and external sites are skipped. A directory fragment
  targets its README. Duplicate headings use GitHub's numbered suffixes.
- `python3 test/docs/check_charts.py` runs the generator twice in separate
  temporary directories using the CSV and XML fixtures. It checks SVG syntax
  and compares the bytes to the checked-in assets. After an intentional change,
  run `python3 docs/charts.py`, review the diff and commit the updated charts.
- Mermaid 11.12.2 renders every `mermaid` block in a headless browser offline.
- Each `cpp`, `c++`, `cxx`, `ino` or `arduino` fence is a standalone Mega 2560
  sketch by default. For statements only, use the fence info string
  `cpp fragment=LD2450` or `cpp fragment=LD2450,LD2451`. The test supplies
  the includes, a global `radar`, `setup()` and an empty `loop()`, and builds
  each listed model separately against this checkout. It never uploads code.
  The `cpp replace=loop` example replaces the final `loop()` in the reading
  guide's sketch. The JSON variant replaces its print statement.
- Native `RadarTarget` output is compared with the documented console lines and
  JSON. The Python viewer decodes sample Arduino output for all three models.
- Chromium checks the README and guides for broken local images and horizontal
  page overflow at 345 and 880 pixels with local GitHub-style CSS. Remote badges
  are excluded. This smoke test cannot judge visual quality.

When intentionally removing or moving a diagram or sketch, review the
per-file minimum counts in [the repository tests](docs/repository.test.mjs).
Run just the parser tests with `node --test test/docs/markdown.test.mjs`.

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
