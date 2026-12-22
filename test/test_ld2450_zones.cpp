#include "../src/LD2450.hpp"
#include <cassert>
#include <iterator>

using namespace esphome::ld245x;

// Zone 1 comes from the LD2450 protocol, sections 2.2.12 and 2.2.13.
// Zone 3 exercises the int16_t limits independently of radar range.
static const ZoneCoordinates zones[] = {
    {1000, 1000, -1000, 5000},
    {-1025, 0, 1025, -1},
    {INT16_MIN, -2, INT16_MAX, 255}
};
static const uint8_t coordinates[] = {
    0xE8, 0x03, 0xE8, 0x03, 0x18, 0xFC, 0x88, 0x13,
    0xFF, 0xFB, 0x00, 0x00, 0x01, 0x04, 0xFF, 0xFF,
    0x00, 0x80, 0xFE, 0xFF, 0xFF, 0x7F, 0xFF, 0x00
};

static void testSet() {
    HardwareSerial uart;
    LD2450 radar;
    radar.begin(uart, false);
    uart.rx = {0xFD, 0xFC, 0xFB, 0xFA, 4, 0, 0xC2, 1, 0, 0, 4, 3, 2, 1};
    assert(radar.setZoneFilter(ZoneFiltering::AreaExcluded, zones[0], zones[1], zones[2]));
    std::vector<uint8_t> expected = {0xFD, 0xFC, 0xFB, 0xFA, 28, 0, 0xC2, 0, 2, 0};
    expected.insert(expected.end(), std::begin(coordinates), std::end(coordinates));
    expected.insert(expected.end(), {4, 3, 2, 1});
    assert(uart.tx == expected);
}

int main() {
    testSet();
}
