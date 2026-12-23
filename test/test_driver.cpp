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
    assert(cars.getTarget(0).directionByte == 0 && cars.getTarget(1).directionByte == 1);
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
    assert(cars.getNrValidTargets() == 5 && ids.size() == 26 && ids.back() == 25);
    assert(cars.getSensorSupportedTargetCount() == 5 && cars.getTarget(4).id == 4);
    assert(cars.getTarget(4).isValid() && !cars.getTarget(5).isValid());
    uart.rx = report;
    uart.rx[7] = 0;
    uart.rx[10] = 2;
    assert(!cars.update() && cars.hasApproachAlarm() && ids.size() == 26);
    uart.rx = {0xF4,0xF3,0xF2,0xF1,2,0,0,0,0xF8,0xF7,0xF6,0xF5};
    assert(cars.update() && !cars.hasApproachAlarm() && cars.getReportedTargetCount() == 0);
    assert(!cars.getTarget(4).isValid() && cars.getNrValidTargets() == 0);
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
    uart.replyOnWrite = ack(0xFF, {2,0,0,4});
    LD245X& base = radar;
    assert(base.beginConfigurationSession());
    assert(base.getCommandBufferSize() == 1024 && base.getProtocolVersion() == 2);
    assert(uart.tx.size() == 28 && uart.tx[6] == 0xFF && uart.tx[20] == 0xFF);
    uart.replyOnWrite.clear();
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

static void testLD2420Commands() {
    HardwareSerial uart;
    LD2420 radar;
    LD245X& base = radar;
    radar.begin(uart, false);
    assert(!base.setSerialPortBaudRate(BaudRate::BAUD_9600));
    assert(!base.restoreFactorySetting() && !base.setBluetoothEnabled() && uart.tx.empty());
    assert(base.rebootModule());
    assert(uart.tx == Bytes({0xFD,0xFC,0xFB,0xFA,2,0,0x68,0,4,3,2,1}));
    uart.rx = ack(0, {6,0,'v','1','.','5','.','4'});
    assert(base.queryFirmwareVersion() && String(base.getFirmwareString()) == "v1.5.4");
    uart.rx = ack(0x11, {0x20,0x24,0x78,0x56,0x34,0xF2});
    assert(radar.querySerialNumber());
    assert(radar.getModuleId() == 0x2420 && radar.getSerialNumber() == 0xF2345678u);
    uart.rx = ack(0x11, {1,2});
    assert(!radar.querySerialNumber() && radar.getModuleId() == 0x2420);

    uart.tx.clear();
    uart.rx = ack(0x12);
    assert(radar.setOutputMode(LD2420::OutputMode::Energy));
    assert(uart.tx == Bytes({0xFD,0xFC,0xFB,0xFA,8,0,0x12,0,0,0,4,0,0,0,4,3,2,1}));
    uart.rx = ack(0x13, {0x64,0,0,0});
    LD2420::OutputMode mode{};
    assert(radar.queryOutputMode(mode) && mode == LD2420::OutputMode::Status);
    uart.tx.clear();
    uart.rx = ack(7);
    assert(radar.setABDParameter(0x10, 40000));
    assert(uart.tx == Bytes({0xFD,0xFC,0xFB,0xFA,8,0,7,0,0x10,0,0x40,0x9C,0,0,4,3,2,1}));
    uint32_t value = 0;
    uart.rx = ack(8, {0x40,0x9C,1,0});
    assert(radar.queryABDParameter(0x10, value) && value == 105536);
    uart.rx = ack(8, {0,0,0});
    assert(!radar.queryABDParameter(0x10, value) && value == 105536);

    uart.rx = ack(0x24, {0,0,2,0,4,0,0,0,64,0,32,0,2,0});
    assert(radar.enterFactoryTestMode());
    const auto& info = radar.getFactoryInfo();
    assert(info.chipCount == 2 && info.channelCount == 4 && info.fftSize == 64 &&
           info.chirpsPerFrame == 32 && info.downsampling == 2);
    const uint8_t regs[] = {1,2,3,4};
    assert(!radar.sendFactoryTestResults(regs, 3));
    uart.rx = ack(0x26);
    assert(radar.sendFactoryTestResults(regs, sizeof(regs)));
    uart.rx = ack(0x25);
    assert(radar.exitFactoryTestMode());

    uart.rx = ack(0x60, {1,2});
    uart.rx[7] = 0x10;
    uint8_t response[2] = {};
    size_t received = 0;
    assert(radar.readExtension(0x60, nullptr, 0, response, sizeof(response), received));
    assert(received == 2 && response[1] == 2);
    uart.rx = ack(0x60, {1,2,3});
    assert(!radar.readExtension(0x60, nullptr, 0, response, sizeof(response), received));
    assert(received == 0);

    // OPEN negotiates 32 bytes per frame. Five register writes need two frames.
    uart.replyOnWrite = ack(0xFF, {2,0,32,0});
    assert(radar.beginConfigurationSession());
    uart.tx.clear();
    uart.replyOnWrite = ack(1);
    const uint16_t pairs[] = {0x41,0xC804,0x42,3,0x43,4,0x44,5,0x45,6};
    assert(radar.writeRegister(0x20, pairs, 5));
    assert(uart.tx.size() == 30 + 18 && uart.tx[10] == 0x41 && uart.tx[40] == 0x45);
    uart.replyOnWrite.clear();
    uart.rx = ack(2, {4,0xC8,3,0});
    uint16_t data[2] = {};
    const uint16_t addresses[] = {0x41,0x42};
    assert(radar.readRegister(0x20, addresses, 2, data));
    assert(data[0] == 0xC804 && data[1] == 3);
    uart.rx = ack(8, Bytes(16, 1));
    const auto last = ack(8, Bytes(4, 2));
    uart.rx.insert(uart.rx.end(), last.begin(), last.end());
    uint8_t names[10] = {}, values[20] = {};
    assert(radar.readABDParameters(names, 5, values, sizeof(values)));
    assert(values[15] == 1 && values[16] == 2);
}

static void testDebugMap() {
    HardwareSerial uart;
    LD2420 radar;
    radar.begin(uart, false);
    uint32_t map[LD2420::MapPoints] = {};
    Bytes report{0,0xAA,0xBF,0x10,0x14};
    for (size_t i = 0; i < LD2420::MapPoints; ++i)
        report.insert(report.end(), {static_cast<uint8_t>(i),0xBB,0xCC,0xDD});
    report.insert(report.end(), {0xFD,0xFC,0xFB,0xFA});
    uart.rx = report;
    assert(!radar.readDebugMap(map, LD2420::MapPoints - 1));
    assert(radar.readDebugMap(map, LD2420::MapPoints));
    assert(map[0] == 0xDDCCBB00u && map[319] == 0xDDCCBB3Fu);
    uart.rx = report;
    uart.rx.back() = 0;
    assert(!radar.readDebugMap(map, LD2420::MapPoints));
    uart.rx = {0xAA,0xBF,0x10,0x14,0,1};
    assert(!radar.readDebugMap(map, LD2420::MapPoints));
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
    energy[9] = 1;
    energy[39] = 0xFE;
    energy[40] = 0xCA;
    energy.insert(energy.end(), {0xF8,0xF7,0xF6,0xF5});
    uart.rx = energy;
    uint16_t gate = 0;
    assert(!sensor.getGateEnergy(0, gate));
    assert(radar.update() && radar.getTarget(0).d == 300);
    assert(sensor.getGateEnergy(0, gate) && gate == 1);
    assert(sensor.getGateEnergy(15, gate) && gate == 0xCAFE);
    assert(!sensor.getGateEnergy(16, gate));
    uart.rx = energy;
    uart.rx.back() = 0;
    assert(!radar.update() && radar.getTarget(0).d == 300);
    uart.rx = energy;
    uart.rx[6] = 0;
    assert(radar.update() && radar.getNrValidTargets() == 0 && !radar.getTarget(0).d);
}

static void testEmptyIdle() {
    HardwareSerial uart;
    LD2451 cars;
    cars.begin(uart, false);
    const Bytes approaching = {0xF4,0xF3,0xF2,0xF1,7,0,1,1,138,40,1,30,21,
                               0xF8,0xF7,0xF6,0xF5};
    uart.rx = approaching;
    assert(cars.update() && cars.getNrValidTargets() == 1 && cars.hasApproachAlarm());

    const auto assertUnchanged = [&]() {
        assert(cars.getNrValidTargets() == 1 && cars.getReportedTargetCount() == 1 &&
               cars.hasApproachAlarm() && cars.getTarget(0).isValid());
    };
    assert(!cars.update());
    assertUnchanged();
    // An empty payload is valid only with a complete matching footer.
    uart.rx = {0xF4,0xF3,0xF2,0xF1,0,0,0xF8,0xF7,0xF6,0x00};
    assert(!cars.update());
    assertUnchanged();
    uart.rx = {0xF4,0xF3,0xF2,0xF1,1,0,0,0xF8,0xF7,0xF6,0xF5};
    assert(!cars.update());
    assertUnchanged();
    uart.rx = {0xF4,0xF3,0xF2,0xF1,0,0,0xF8,0xF7,0xF6,0xF5};
    assert(cars.update() && cars.getNrValidTargets() == 0 &&
           cars.getReportedTargetCount() == 0 && !cars.hasApproachAlarm() &&
           !cars.getTarget(0).isValid());
    uart.rx = approaching;
    assert(cars.update() && cars.getNrValidTargets() == 1 && cars.hasApproachAlarm());
}

int main() {
    testEmptyIdle();
#ifndef DEBUG_DISABLE_ALL
    Debug::trace("hidden %d", 42);
    Debug::println(Debug::DEBUG, false, "hidden");
    assert(Serial.text.empty());
#endif
    testReports();
    testFrameBoundaries();
    testPresence();
    testDebugMap();
    testLD2420Commands();
    testLD2420();
    testVehicles();
    testConfiguration();
    testCommands();
#ifdef DEBUG_DISABLE_ALL
    assert(Serial.text.empty());
#endif
}
