#pragma once

#include <algorithm>
#include <chrono>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <thread>

class Print;
using String = std::string;
using std::min;

inline uint16_t word(uint8_t high, uint8_t low) { return (high << 8) | low; }
inline uint8_t lowByte(uint16_t value) { return value & 0xFF; }
inline uint8_t highByte(uint16_t value) { return value >> 8; }

inline unsigned long millis() {
    using namespace std::chrono;
    static const auto start = steady_clock::now();
    return duration_cast<milliseconds>(steady_clock::now() - start).count();
}

inline void delay(unsigned long ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}
