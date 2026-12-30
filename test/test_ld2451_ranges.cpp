// Host-only LD2451 V1.03 wire checks. Use test/stubs, never a serial port.
#include <LD2451.hpp>
#include "test_assert.hpp"
#include <cstdio>

using namespace esphome::ld245x;
using Byte = uint8_t;
using Bytes = std::vector<Byte>;
static HardwareSerial uart;
static LD2451 radar;

static Bytes packet(Byte cmd, bool reply, int n) {
    Bytes b{0xFD, 0xFC, 0xFB, 0xFA, Byte(2 + 2 * reply + n), 0, cmd, Byte(reply)};
    b.resize(b.size() + 2 * reply + n);
    for (Byte footer = 4; footer > 0; --footer)
        b.push_back(footer);
    return b;
}
static void checkTx(const Bytes &b) {
    assert(uart.tx == b);
    uart.tx.clear();
}
// Set and query have independent expected frames. Invalid requests must send nothing.
static void checkSettings(Byte cmd, Byte a, Byte b, Byte c, Byte d, bool valid) {
    static const Bytes ack2 = packet(2, true, 0), ack3 = packet(3, true, 0);
    static const Bytes q2 = packet(0x12, false, 0), q3 = packet(0x13, false, 0);
    static Bytes tx = packet(2, false, 4), rx = packet(0x12, true, 4);
    tx[6] = cmd;
    rx[6] = cmd + 16;
    rx[10] = tx[8] = a;
    rx[11] = tx[9] = b;
    rx[12] = tx[10] = c;
    rx[13] = tx[11] = d;
    uart.replyOnWrite = cmd == 2 ? ack2 : ack3;
    bool ok = cmd == 2 ? radar.setDetection({a, LD2451::Direction(b), c, d}) : radar.setSensitivity({a, b});
    assert(ok == valid);
    if (valid)
        checkTx(tx);
    else
        assert(uart.tx.empty());
    uart.replyOnWrite = rx;
    LD2451::Detection det{77, LD2451::Direction::Both, 9, 8};
    LD2451::Sensitivity sens{4, 6};
    if (cmd == 2) {
        assert(radar.queryDetection(det) == valid);
        checkTx(q2);
        assert(det.maxDistanceM == (valid ? a : 77) && Byte(det.direction) == (valid ? b : 2));
        assert(det.minSpeedKmh == (valid ? c : 9) && det.noTargetDelayS == (valid ? d : 8));
    } else {
        assert(radar.querySensitivity(sens) == valid);
        checkTx(q3);
        assert(sens.consecutiveHits == (valid ? a : 4) && sens.snrLevel == (valid ? b : 6));
    }
}
static void checkInputRanges() {
    radar.begin(uart, false);
    for (int id = 0; id < 256; ++id) {
        uart.replyOnWrite = packet(0xa1, true, 0);
        bool valid = id >= 1 && id <= 8;
        assert(radar.setSerialPortBaudRate(BaudRate(id)) == valid);
        if (valid) {
            Bytes tx = packet(0xa1, false, 2);
            tx[8] = Byte(id);
            checkTx(tx);
        } else
            assert(uart.tx.empty());
        if (id < 10)
            checkSettings(2, Byte(id), 1, 1, 1, false);
        if (id > 2)
            checkSettings(2, 100, Byte(id), 1, 1, false);
        if (id > 120)
            checkSettings(2, 100, 1, Byte(id), 1, false);
        for (int snr = 0; snr < 256; ++snr)
            checkSettings(3, Byte(id), Byte(snr), 0, 0,
                          id >= 1 && id <= 10 && (snr == 0 || (snr >= 3 && snr <= 8)));
    }
    for (int i = 12; i <= 13; ++i) {
        uart.replyOnWrite = packet(0x13, true, 4);
        uart.replyOnWrite[10] = 2;
        uart.replyOnWrite[i] = 1;
        LD2451::Sensitivity s{5, 3};
        assert(!radar.querySensitivity(s) && s.consecutiveHits == 5 && s.snrLevel == 3);
        checkTx(packet(0x13, false, 0));
    }
}

static void checkBadReplies() {
    for (auto cmd : {0xFF, 0xFE, 2, 0x12, 3, 0x13, 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5}) {
        for (int error = 0; error < 5; ++error) {
            HardwareSerial link;
            LD2451 r;
            r.begin(link, false);
            int n = cmd == 0xA0 ? 8 : cmd == 0xA5 ? 6 : cmd == 0xFF || cmd == 0x12 || cmd == 0x13 ? 4 : 0;
            auto &ack = link.replyOnWrite;
            ack = packet(Byte(cmd), true, n);
            if (cmd == 0x12 || cmd == 0x13)
                ack[10] = 10;
            switch (error) {
            case 0:
                ack[8] = 1;
                break;
            case 1:
                ack[9] = 1;
                break;
            case 2:
                ack[6] = 0x99;
                break;
            case 3:
                ack.back() = 0;
                break;
            case 4:
                ack.clear();
                break;
            }
            LD2451::Detection d{};
            LD2451::Sensitivity s{};
            switch (cmd) {
            case 0xFF:
                assert(!r.beginConfigurationSession());
                break;
            case 0xFE:
                assert(!r.endConfigurationSession());
                break;
            case 2:
                assert(!r.setDetection({100, LD2451::Direction::Both, 1, 1}));
                break;
            case 0x12:
                assert(!r.queryDetection(d));
                break;
            case 3:
                assert(!r.setSensitivity({2, 0}));
                break;
            case 0x13:
                assert(!r.querySensitivity(s));
                break;
            case 0xA0:
                assert(!r.queryFirmwareVersion());
                break;
            case 0xA1:
                assert(!r.setSerialPortBaudRate(BaudRate::BAUD_115200));
                break;
            case 0xA2:
                assert(!r.restoreFactorySetting());
                break;
            case 0xA3:
                assert(!r.rebootModule());
                break;
            case 0xA4:
                assert(!r.setBluetoothEnabled(false));
                break;
            case 0xA5:
                assert(!r.queryMacAddress());
                break;
            }
            assert(!link.tx.empty());
        }
    }
}

int main() {
    checkInputRanges();
    checkBadReplies();
    std::printf(
        "ring=%d, passed baud 256, sensitivity 65536 + 2 reserved, invalid detection 398, ACK errors 60\n",
        LD245X_USE_CIRCULAR_BUFFER);
    unsigned count = 0;
    for (int a = 10; a <= 255; ++a)
        for (int b = 0; b <= 2; ++b)
            for (int c = 0; c <= 120; ++c)
                for (int d = 0; d <= 255; ++d) {
                    checkSettings(2, Byte(a), Byte(b), Byte(c), Byte(d), true);
                    ++count;
                }
    std::printf("ring=%d, passed valid detection %u (set and query)\n", LD245X_USE_CIRCULAR_BUFFER, count);
}
