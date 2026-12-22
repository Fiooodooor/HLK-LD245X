#pragma once

#include <algorithm>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <string>

using String = std::string;
using std::min;
constexpr int HEX = 16;

inline uint16_t word(uint8_t high, uint8_t low) { return (high << 8) | low; }
inline uint8_t lowByte(uint16_t value) { return value & 0xFF; }
inline uint8_t highByte(uint16_t value) { return value >> 8; }

// Advance time even when the driver is polling an empty stream.
inline unsigned long millis() {
    static unsigned long now = 0;
    return ++now;
}
inline void delay(unsigned long) {}

inline struct DebugSerial {
    template<typename... Args> void print(Args...) {}
    template<typename... Args> void printf(Args...) {}
    void println() {}
} Serial;
