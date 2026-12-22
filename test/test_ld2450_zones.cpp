#include "../src/LD2450.hpp"
#include "test_assert.hpp"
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

struct TestRadar : LD2450 {
    using LD2450::_zoneFiltering;
    using LD2450::_zones;
};

static void checkQueriedZones(const TestRadar& radar) {
    assert(radar._zoneFiltering == ZoneFiltering::AreaOnly);
    for (int i = 0; i < 3; ++i) {
        assert(radar._zones[i].x1 == zones[i].x1);
        assert(radar._zones[i].y1 == zones[i].y1);
        assert(radar._zones[i].x2 == zones[i].x2);
        assert(radar._zones[i].y2 == zones[i].y2);
    }
}

static void testQuery() {
    HardwareSerial uart;
    TestRadar radar;
    radar.begin(uart, false);
    uart.rx = {0xFD, 0xFC, 0xFB, 0xFA, 30, 0, 0xC1, 1, 0, 0, 1, 0};
    uart.rx.insert(uart.rx.end(), std::begin(coordinates), std::end(coordinates));
    uart.rx.insert(uart.rx.end(), {4, 3, 2, 1});
    assert(radar.queryZoneFilter());
    checkQueriedZones(radar);

    const String json = radar.getZoneFilter();
    assert(json.front() == '{' && json.back() == '}');
    assert(json.find("\"z1\":{\"x1\":-1025") != String::npos);

    // A short ACK or an unknown mode must leave the entire cache intact.
    uart.rx = {0xFD, 0xFC, 0xFB, 0xFA, 6, 0, 0xC1, 1, 0, 0, 2, 0, 4, 3, 2, 1};
    assert(!radar.queryZoneFilter());
    checkQueriedZones(radar);
    uart.rx = {0xFD, 0xFC, 0xFB, 0xFA, 30, 0, 0xC1, 1, 0, 0, 2, 1};
    uart.rx.insert(uart.rx.end(), 24, 0);
    uart.rx.insert(uart.rx.end(), {4, 3, 2, 1});
    assert(!radar.queryZoneFilter());
    checkQueriedZones(radar);
}

static void testTracking() {
    HardwareSerial uart;
    LD2450 radar;
    radar.begin(uart, false);
    // In a tracking report a set bit 15 means positive magnitude.
    uart.rx = {0xAA, 0xFF, 0x03, 0x00,
               0x01, 0x04, 0x01, 0x84, 0x02, 0x00, 0x40, 0x00,
               0, 0, 0, 0, 0, 0, 0, 0,
               0, 0, 0, 0, 0, 0, 0, 0, 0x55, 0xCC};
    assert(radar.update());
    const RadarTarget target = radar.getTarget(0);
    assert(target.isValid() && target.x == -1025 && target.y == 1025 && target.v == -2);
}

static void testAllSignedWords() {
    for (int32_t n = INT16_MIN; n <= INT16_MAX; ++n) {
        const auto raw = static_cast<uint16_t>(n);
        assert(LD245X::encodeSignedWord(static_cast<int16_t>(n)) == raw);
        assert(LD245X::decodeSignedWord(lowByte(raw), highByte(raw)) == n);
    }
}

int main() {
    testAllSignedWords();
    testSet();
    testTracking();
    testQuery();
}
