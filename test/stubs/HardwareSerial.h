#pragma once

#include "Arduino.h"
#include <vector>

// Feed complete frames to the driver's circular buffer and capture UART writes.
class HardwareSerial {
public:
    std::vector<uint8_t> rx, tx;
    // Simulate each OPEN reply arriving after its corresponding UART write.
    std::vector<uint8_t> replyOnWrite;

    int available() const { return static_cast<int>(rx.size()); }

    int read() {
        if (rx.empty()) return -1;
        const int byte = rx.front();
        rx.erase(rx.begin());
        return byte;
    }

    bool findUntil(const char* target, size_t n, const char* stop, size_t m) {
        while (!rx.empty()) {
            const bool found = rx.size() >= n && !memcmp(rx.data(), target, n);
            if (found || (rx.size() >= m && !memcmp(rx.data(), stop, m))) {
                rx.erase(rx.begin(), rx.begin() + (found ? n : m));
                return found;
            }
            read();
        }
        return false;
    }

    size_t readBytes(uint8_t* dst, size_t count) {
        count = min(count, rx.size());
        std::copy_n(rx.begin(), count, dst);
        rx.erase(rx.begin(), rx.begin() + count);
        return count;
    }

    size_t write(const uint8_t* data, size_t count) {
        tx.insert(tx.end(), data, data + count);
        rx.insert(rx.end(), replyOnWrite.begin(), replyOnWrite.end());
        return count;
    }

    void flush() {}
};

using Stream = HardwareSerial;
