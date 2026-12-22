#include "../src/LD2450.hpp"
#include "../src/LD2451.hpp"
#include "../src/LD2420.hpp"
#include <cassert>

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

int main() {
    testReports();
}
