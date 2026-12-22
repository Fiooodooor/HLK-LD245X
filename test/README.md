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
```

### Arduino Testing

For Arduino-specific tests, you can use frameworks like:
- [ArduinoUnit](https://github.com/mmurdoch/arduinounit)
- [Unity](https://github.com/ThrowTheSwitch/Unity)
- [AUnit](https://github.com/bxparks/AUnit)

## Test Coverage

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
- RadarTarget encoding/decoding
- Frame parsing with various data patterns
- Math optimization accuracy
- Performance benchmarks
- Edge cases and error handling
