#pragma once

#include <algorithm>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sstream>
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

class Print {
public:
    std::string text;

    template<typename T> void print(const T& value) {
        std::ostringstream stream;
        stream << value;
        text += stream.str();
    }
    void print(uint8_t value, int) { printf("%X", static_cast<unsigned>(value)); }
    void println() { text += "\r\n"; }

    template<typename... Args> void printf(const char* format, Args... args) {
        char buffer[256];
        snprintf(buffer, sizeof(buffer), format, args...);
        text += buffer;
    }
};

inline Print Serial;
