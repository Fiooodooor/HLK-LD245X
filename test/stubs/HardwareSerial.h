#pragma once

#include "Arduino.h"
#include <vector>

// Feed complete frames to the driver's circular buffer and capture UART writes.
class HardwareSerial {
public:
    std::vector<uint8_t> rx, tx;

    int available() const { return static_cast<int>(rx.size()); }

    size_t readBytes(uint8_t* dst, size_t count) {
        count = min(count, rx.size());
        std::copy_n(rx.begin(), count, dst);
        rx.erase(rx.begin(), rx.begin() + count);
        return count;
    }

    size_t write(const uint8_t* data, size_t count) {
        tx.insert(tx.end(), data, data + count);
        return count;
    }

    void flush() {}
};

using Stream = HardwareSerial;
