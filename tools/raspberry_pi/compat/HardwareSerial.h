#pragma once

#include "Arduino.h"
#include <asm/termbits.h>
#include <cerrno>
#include <fcntl.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <system_error>
#include <unistd.h>

// Read-only Linux adapter for the buffered driver. No sensor commands.
class HardwareSerial {
    int fd;

public:
    HardwareSerial(const char* path, unsigned baud)
        : fd(::open(path, O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC)) {
        if (fd < 0) throw std::system_error(errno, std::generic_category(), path);

        // termios2 supports the LD2450's nonstandard 256000 baud rate.
        termios2 tty{};
        tty.c_cflag = BOTHER | CS8 | CLOCAL | CREAD;
        tty.c_ispeed = tty.c_ospeed = baud;
        if (ioctl(fd, TCSETS2, &tty) < 0 || ioctl(fd, TCGETS2, &tty) < 0) {
            const int error = errno;
            ::close(fd);
            throw std::system_error(error, std::generic_category(), path);
        }
        if (tty.c_ispeed != baud || tty.c_ospeed != baud) {
            ::close(fd);
            throw std::runtime_error("Serial device did not accept the requested baud rate");
        }
    }

    ~HardwareSerial() { ::close(fd); }
    HardwareSerial(const HardwareSerial&) = delete;
    HardwareSerial& operator=(const HardwareSerial&) = delete;

    int available() const {
        int count = 0;
        if (ioctl(fd, FIONREAD, &count) < 0)
            throw std::system_error(errno, std::generic_category(), "FIONREAD");
        return count;
    }

    int read() {
        uint8_t byte;
        return readBytes(&byte, 1) == 1 ? byte : -1;
    }

    size_t readBytes(uint8_t* data, size_t count) {
        const auto n = ::read(fd, data, count);
        if (n >= 0) return static_cast<size_t>(n);
        if (errno == EAGAIN || errno == EINTR) return 0;
        throw std::system_error(errno, std::generic_category(), "read");
    }

    size_t write(const uint8_t*, size_t) { return 0; }
    void flush() {}
};

using Stream = HardwareSerial;
