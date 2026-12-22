#include "../src/HLK-LD245X.h"
#include "test_assert.hpp"

using namespace esphome::ld245x;
using Bytes = std::vector<uint8_t>;

static void testReports() {
    HardwareSerial uart;
    LD2450 radar;
    radar.begin(uart, false);
    Bytes empty(30, 0);
    empty[0] = 0xAA;
    empty[1] = 0xFF;
    empty[2] = 3;
    empty[28] = 0x55;
    empty[29] = 0xCC;
    uart.rx = empty;
    uart.rx[26] = 64; // Only the third slot has a valid resolution.
    assert(radar.update());
    assert(radar.getNrValidTargets() == 1 && radar.getTarget(2).isValid());
    uart.rx = empty;
    assert(radar.update() && radar.getNrValidTargets() == 0);
    assert(!radar.getTarget(2).isValid());
    uart.rx = empty;
    uart.rx[3] = 0x20; // An invalid header must not wrap to a 24-byte payload.
    assert(!radar.update());

    // A long run of noise followed by a header split across buffer fills.
    uart.rx.assign(625, 0x11);
    uart.rx.insert(uart.rx.end(), empty.begin(), empty.end());
    uart.rx.insert(uart.rx.end(), empty.begin(), empty.end());
    assert(radar.update());
    assert(radar.waitForSensorMessage());
    assert(radar.update());
#if LD245X_USE_CIRCULAR_BUFFER && LD245X_ENABLE_PERFORMANCE_STATS
    assert(radar.getSyncLosses() > 0);
    assert(radar.getFramesProcessed() == 4);
    radar.resetPerformanceStats();
    assert(radar.getSyncLosses() == 0 && radar.getFramesProcessed() == 0);
#endif

    LD2451 cars;
    cars.begin(uart, false);
    uart.rx = {0xF4,0xF3,0xF2,0xF1, 12,0, 2,1, 138,40,0,60,21, 118,30,1,60,15, 0xF8,0xF7,0xF6,0xF5};
    assert(cars.update() && cars.getNrValidTargets() == 2);
    assert(cars.getTarget(0).v == 60 && cars.getTarget(1).v == -60);
    uart.rx = {0xF4,0xF3,0xF2,0xF1, 7,0, 2,1, 138,40,0,60,21, 0xF8,0xF7,0xF6,0xF5};
    assert(!cars.update() && cars.getNrValidTargets() == 2);
    uart.rx = {0xF4,0xF3,0xF2,0xF1, 7,0, 1,1, 138,40,0,60,21, 0xF8,0xF7,0xF6,0xF5};
    assert(cars.update() && cars.getNrValidTargets() == 1 && !cars.getTarget(1).isValid());
    uart.rx = {0xF4,0xF3,0xF2,0xF1, 2,0, 0,0, 0xF8,0xF7,0xF6,0xF5};
    assert(cars.update() && cars.getNrValidTargets() == 0 && !cars.getTarget(0).isValid());
}

static Bytes ack(uint8_t command, Bytes data = {}) {
    assert(data.size() <= 508);
    const auto length = static_cast<uint16_t>(4 + data.size());
    Bytes frame = {0xFD, 0xFC, 0xFB, 0xFA, lowByte(length), highByte(length), command, 1, 0, 0};
    frame.insert(frame.end(), data.begin(), data.end());
    frame.insert(frame.end(), {4, 3, 2, 1});
    return frame;
}

static void testFrameBoundaries() {
    // Shift a complete tracking report and ACK across UART reads and ring wraps.
    for (size_t prefix = 0; prefix < 512; ++prefix) {
        HardwareSerial uart;
        LD2450 radar;
        radar.begin(uart, false);
        uart.rx.assign(prefix, 0x33);
        uart.rx.insert(uart.rx.end(), {0xAA,0xFF,3,0, 1,0,1,128,0,0,64,0});
        uart.rx.insert(uart.rx.end(), 16, 0);
        uart.rx.insert(uart.rx.end(), {0x55,0xCC});
        const Bytes reply = ack(0x91, {1,0});
        uart.rx.insert(uart.rx.end(), reply.begin(), reply.end());
        assert(radar.update() && radar.getNrValidTargets() == 1);
        assert(radar.getTarget(0).x == -1 && radar.getTarget(0).y == 1);
        assert(radar.queryTargetTrackingMode());
    }
}

static void testVehicles() {
    HardwareSerial uart;
    LD2451 cars;
    cars.begin(uart, false);
    using Direction = LD2451::Direction;
    assert(!cars.setBluetoothEnabled() && !cars.queryMacAddress());
    assert(!cars.setDetection({9, Direction::Both, 1, 0}));
    assert(!cars.setDetection({10, Direction::Both, 121, 0}));
    assert(!cars.setSensitivity({0, 0}) && !cars.setSensitivity({2, 2}));
    assert(uart.tx.empty());
    uart.rx = ack(0x02);
    assert(cars.setDetection({100, Direction::Approaching, 5, 2}));
    assert(uart.tx == Bytes({0xFD,0xFC,0xFB,0xFA,6,0,2,0,100,1,5,2,4,3,2,1}));
    uart.tx.clear();
    LD2451::Detection detection{};
    uart.rx = ack(0x12, {100,1,5,2});
    assert(cars.queryDetection(detection));
    assert(detection.maxDistanceM == 100 && detection.direction == Direction::Approaching &&
           detection.minSpeedKmh == 5 && detection.noTargetDelayS == 2);
    assert(uart.tx == Bytes({0xFD,0xFC,0xFB,0xFA,2,0,0x12,0,4,3,2,1}));
    uart.rx = ack(0x12, {20,3,5,0});
    assert(!cars.queryDetection(detection) && detection.maxDistanceM == 100);
    uart.tx.clear();
    uart.rx = ack(3);
    assert(cars.setSensitivity({2,8}));
    assert(uart.tx == Bytes({0xFD,0xFC,0xFB,0xFA,6,0,3,0,2,8,0,0,4,3,2,1}));
    LD2451::Sensitivity sensitivity{};
    uart.rx = ack(0x13, {1,0,0,0});
    assert(cars.querySensitivity(sensitivity));
    assert(sensitivity.consecutiveHits == 1 && sensitivity.snrLevel == 0);
    uart.rx = ack(0x13, {2,8});
    assert(!cars.querySensitivity(sensitivity) && sensitivity.consecutiveHits == 1);
    uart.rx = ack(3);
    uart.rx[8] = 1;
    const auto success = ack(3);
    uart.rx.insert(uart.rx.end(), success.begin(), success.end());
    assert(!cars.setSensitivity({1,0})); // Do not skip a matching failure.
    assert(cars.setSensitivity({1,0}));
    uart.rx = ack(0xA0, {0x51,0x24,1,1,0x10,0x15,5,0x24});
    assert(cars.queryFirmwareVersion() && cars.getFirmwareType() == 0x2451);
    assert(String(cars.getFirmwareString()) == "V1.01.24051510");

    Bytes ids;
    cars.onTarget([](const RadarTarget& target, void* context) {
        static_cast<Bytes*>(context)->push_back(target.id);
    }, &ids);
    // A synthetic N-record report spans more than one 128-byte RX buffer.
    Bytes report{0xF4,0xF3,0xF2,0xF1,132,0,26,1};
    for (int i = 0; i < 26; ++i) report.insert(report.end(), {138,40,0,60,21});
    report.insert(report.end(), {0xF8,0xF7,0xF6,0xF5});
    uart.rx = report;
    assert(cars.update() && cars.hasApproachAlarm() && cars.getReportedTargetCount() == 26);
    assert(cars.getNrValidTargets() == 3 && ids.size() == 26 && ids.back() == 25);
    uart.rx = report;
    uart.rx[7] = 0;
    uart.rx[10] = 2;
    assert(!cars.update() && cars.hasApproachAlarm() && ids.size() == 26);
    uart.rx = {0xF4,0xF3,0xF2,0xF1,2,0,0,0,0xF8,0xF7,0xF6,0xF5};
    assert(cars.update() && !cars.hasApproachAlarm() && cars.getReportedTargetCount() == 0);
}

static void testConfiguration() {
    HardwareSerial uart;
    LD2450 radar;
    radar.begin(uart, false);
    uart.rx = ack(0xFF, {1,0,64,0});
    assert(radar.beginConfigurationSession());
    assert(uart.tx == Bytes({0xFD,0xFC,0xFB,0xFA,4,0,0xFF,0,1,0,4,3,2,1}));
    assert(radar.getProtocolVersion() == 1 && radar.getCommandBufferSize() == 64);
    uart.rx = ack(0xFF, {2,0});
    assert(!radar.beginConfigurationSession() && radar.getProtocolVersion() == 1);
    uart.rx = ack(0xA0, {0,0,2,1,0x16,0x24,6,0x22});
    assert(radar.queryFirmwareVersion() && String(radar.getFirmwareString()) == "V1.02.22062416");
    uart.rx = ack(0x80);
    assert(radar.setSingleTargetTracking());
    assert(radar.getTargetTrackingMode() == TrackingMode::SingleTargetTracking);
    uart.rx = ack(0x90);
    assert(radar.setMultiTargetTracking());
    assert(radar.getTargetTrackingMode() == TrackingMode::MultiTargetTracking);
    uart.tx.clear();
    uart.rx = ack(0xA4);
    assert(radar.setBluetoothEnabled());
    assert(uart.tx == Bytes({0xFD,0xFC,0xFB,0xFA,4,0,0xA4,0,1,0,4,3,2,1}));
    uart.rx = ack(0xA1);
    assert(radar.setSerialPortBaudRate(BaudRate::BAUD_115200));
    uart.rx = ack(0xA2);
    assert(radar.restoreFactorySetting());
    ZoneCoordinates zone;
    assert(radar.getZoneFilteringMode() == ZoneFiltering::Disabled);
    assert(radar.getZone(2, zone) && !radar.getZone(3, zone));
    uart.rx = ack(0xFE);
    assert(radar.endConfigurationSession());
}

static void testCommands() {
    HardwareSerial uart;
    LD2450 radar;
    radar.begin(uart, false);
    uart.rx = ack(0xA5, {1,2,3,4,5,6});
    assert(radar.queryMacAddress());
    uart.rx = ack(0xA5, {7,8});
    assert(!radar.queryMacAddress());
    assert(String(radar.getMacAddressString()) == "01:02:03:04:05:06");
    uart.rx = ack(0x91, {1,0});
    assert(radar.queryTargetTrackingMode());
    uart.rx = ack(0x91);
    assert(!radar.queryTargetTrackingMode());
    uart.rx = {0xFD,0xFC,0xFB,0xFA, 3,0, 0xA3,1,0, 4,3,2,1};
    assert(!radar.rebootModule());
    uart.rx = ack(0xA3);
    assert(radar.rebootModule());
    uart.rx = ack(0xA3);
    assert(!radar.update());
    uart.tx.clear();
    assert(!radar.setZoneFilter(ZoneFiltering::Unknown));
    assert(!radar.setSerialPortBaudRate(static_cast<BaudRate>(0)));
    assert(uart.tx.empty());
}

static void testLD2420() {
    HardwareSerial uart;
    LD2420 radar;
    radar.begin(uart, false);
    uart.rx = ack(0x00, {5,0,'1','.','5','.','4'});
    assert(radar.queryFirmwareVersion());
    assert(String(radar.getLD2420FirmwareString()) == "1.5.4");
    uart.rx = ack(0x00, {255,255,1,2,3,4,5,6});
    assert(!radar.queryFirmwareVersion());
    uart.rx = ack(0x11);
    assert(!radar.endConfigurationSession());
    uart.rx = ack(0xFE);
    uart.rx.insert(uart.rx.begin(), {0x22, 0xFD, 0xFC}); // header after unaligned noise
    assert(radar.endConfigurationSession());
    uart.tx.clear();
    // The full 32-parameter reply plus framing exceeds a 128-byte RX ring.
    const uint8_t names[64] = {};
    uint8_t values[128] = {};
    uart.rx = ack(0x08, Bytes(128, 42));
    assert(radar.readABDParameters(names, 32, values, sizeof(values)));
    assert(values[0] == 42 && values[127] == 42);
    uart.tx.clear();
    const uint8_t oversized[245] = {};
    assert(!radar.configureSystemParameters(oversized, sizeof(oversized)));
    assert(!radar.sendCustomCommand(0x60, nullptr, 3));
    assert(!radar.readRegister(0, nullptr, 1, nullptr));
    assert(!radar.writeRegister(0, nullptr, 1));
    assert(uart.tx.empty());
}

static void testPresence() {
    HardwareSerial uart;
    LD2420 sensor;
    LD245X& radar = sensor;
    radar.begin(uart, false);
    const String reports = "\r\nRange 77\r\nON\r\nRange \r\nRange 99999\r\nRange 150\r\nOFF\r\n";
    uart.rx.assign(reports.begin(), reports.end());
    assert(radar.update() && radar.getNrValidTargets() == 1);
    assert(radar.update() && radar.getTarget(0).d == 150);
    assert(radar.update() && !radar.getTarget(0).isValid());

    // Presence, distance in cm, then 16 little-endian energy values.
    Bytes energy = {0xF4,0xF3,0xF2,0xF1, 35,0, 1,44,1};
    energy.insert(energy.end(), 32, 0);
    energy.insert(energy.end(), {0xF8,0xF7,0xF6,0xF5});
    uart.rx = energy;
    assert(radar.update() && radar.getTarget(0).d == 300);
    uart.rx = energy;
    uart.rx.back() = 0;
    assert(!radar.update() && radar.getTarget(0).d == 300);
    uart.rx = energy;
    uart.rx[6] = 0;
    assert(radar.update() && radar.getNrValidTargets() == 0 && !radar.getTarget(0).d);
}

int main() {
#ifndef DEBUG_DISABLE_ALL
    Debug::trace("hidden %d", 42);
    Debug::println(Debug::DEBUG, false, "hidden");
    assert(Serial.text.empty());
#endif
    testReports();
    testFrameBoundaries();
    testPresence();
    testLD2420();
    testVehicles();
    testConfiguration();
    testCommands();
#ifdef DEBUG_DISABLE_ALL
    assert(Serial.text.empty());
#endif
}
