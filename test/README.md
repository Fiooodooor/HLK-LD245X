# HLK-LD245X Tests

This directory contains unit tests for the HLK-LD245X library.

## Running Tests

### Desktop Testing (Native C++)

Run the native tests on a desktop system with a C++17 compiler.

```bash
cd test
g++ -std=c++17 test_circular_buffer.cpp -o test_circular_buffer
./test_circular_buffer
g++ -std=c++17 -Wall -Wextra -Istubs -DARDUINO=100 -DFORCE_HARDWARE_SERIAL \
  test_ld2450_zones.cpp ../src/LD2450.cpp ../src/LD245X.cpp ../src/RadarTarget.cpp \
  -o test_ld2450_zones
g++ -std=c++17 -Wall -Wextra -Istubs -DARDUINO=100 -DFORCE_HARDWARE_SERIAL -DDEBUG_LEVEL=5 \
  test_debug_output.cpp ../src/LD2450.cpp ../src/LD245X.cpp ../src/RadarTarget.cpp \
  -o test_debug_output
./test_ld2450_zones
./test_debug_output
for mode in 0 1; do
  g++ -std=c++17 -Wall -Wextra -Istubs -DARDUINO=100 -DLD245X_USE_INTEGER_MATH=$mode \
    test_radar_target.cpp ../src/RadarTarget.cpp -o test_radar_target && ./test_radar_target
  g++ -std=c++17 -Wall -Wextra -Istubs -DARDUINO=100 -DFORCE_HARDWARE_SERIAL \
    -DLD245X_USE_CIRCULAR_BUFFER=$mode -DLD245X_RX_BUFFER_SIZE=128 \
    test_driver.cpp ../src/*.cpp -o test_driver && ./test_driver
done
```

### Arduino Testing

For Arduino-specific tests, you can use frameworks like:
- [ArduinoUnit](https://github.com/mmurdoch/arduinounit)
- [Unity](https://github.com/ThrowTheSwitch/Unity)
- [AUnit](https://github.com/bxparks/AUnit)

## Test Coverage

- `test_driver.cpp` - Checks all three sensors with and without the ring buffer.
  Covers sparse detections, empty reports, synchronization after noise, malformed
  acknowledgements, LD2420 presence lines, range and energy packets. CI also runs
  these tests with AddressSanitizer and UndefinedBehaviorSanitizer.
- `test_radar_target.cpp` - Checks bearings in both math modes, invalid targets,
  exact output sizes and truncated JSON arrays.

- `test_debug_output.cpp` - Checks the default output, redirection across driver files and restoration
- `test_ld2450_zones.cpp` - Exercises the driver with a simulated UART
  - Exact C2 command bytes for all three zones, including negative coordinates
  - Reading all three zones from C1 and retaining settings after invalid replies
  - Sign-magnitude decoding of live LD2450 targets
- `test_circular_buffer.cpp` - Tests for the CircularBuffer template class
  - Write/read operations
  - Wraparound behavior
  - Pattern finding
  - Bulk operations
  - Discard functionality

## Future Tests

Planned test coverage:
- Replay UART captures from multiple firmware revisions
- Performance benchmarks
- Edge cases and error handling
