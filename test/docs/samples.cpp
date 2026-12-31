#include "RadarTarget.hpp"
#include <iostream>

using esphome::ld245x::RadarTarget;

int main() {
    // LD2450 signed magnitudes: -3000 mm, +4000 mm, -125 cm/s, 64 mm resolution.
    const uint8_t person[] = {0xb8, 0x0b, 0xa0, 0x8f, 125, 0, 64, 0};
    RadarTarget target(person, sizeof(person));
    std::cout << target.format() << '\n' << target.toJson() << '\n';

    // LD2451: +10 degrees, 40 m, approaching, 60 km/h, SNR 21.
    const uint8_t vehicle[] = {138, 40, 0, 60, 21};
    target.setFromRaw5Bytes(vehicle, sizeof(vehicle));
    std::cout << target.format() << '\n';
}
