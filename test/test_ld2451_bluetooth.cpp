// Run the actual sketch against the host UART stubs.
#include <LD2451.hpp>
#include "test_assert.hpp"

struct Console : Print {
    int pending = -1;
    void begin(unsigned long) {}
    int available() const { return pending != -1; }
    int read() {
        int c = pending;
        pending = -1;
        return c;
    }
    void println(const char *line) {
        print(line);
        Print::println();
    }
} console;

struct TestPort : HardwareSerial {
    void begin(unsigned long) {}
} Serial1;

#define Serial console
#include "../examples/LD2451Bluetooth/LD2451Bluetooth.ino"
#undef Serial

using Bytes = std::vector<uint8_t>;

static void check(int key, Bytes replies, const Bytes &requests, const char *message) {
    Serial1 = TestPort{};
    console = Console{};
    setup();
    assert(Serial1.tx.empty());
    console.pending = key;
    Serial1.rx = replies;
    loop();
    assert(Serial1.tx == requests);
    assert(console.text.find(message) != std::string::npos);
}

static Bytes operator+(Bytes a, const Bytes &b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

int main() {
    const Bytes enter{0xFD, 0xFC, 0xFB, 0xFA, 4, 0, 0xFF, 0, 1, 0, 4, 3, 2, 1};
    const Bytes reboot{0xFD, 0xFC, 0xFB, 0xFA, 2, 0, 0xA3, 0, 4, 3, 2, 1};
    const Bytes close{0xFD, 0xFC, 0xFB, 0xFA, 2, 0, 0xFE, 0, 4, 3, 2, 1};
    const Bytes opened{0xFD, 0xFC, 0xFB, 0xFA, 8, 0, 0xFF, 1, 0, 0, 1, 0, 0, 0, 4, 3, 2, 1};
    const Bytes accepted{0xFD, 0xFC, 0xFB, 0xFA, 4, 0, 0xA4, 1, 0, 0, 4, 3, 2, 1};
    const Bytes rejected{0xFD, 0xFC, 0xFB, 0xFA, 4, 0, 0xA4, 1, 1, 0, 4, 3, 2, 1};
    const Bytes restarted{0xFD, 0xFC, 0xFB, 0xFA, 4, 0, 0xA3, 1, 0, 0, 4, 3, 2, 1};
    const Bytes closed{0xFD, 0xFC, 0xFB, 0xFA, 4, 0, 0xFE, 1, 0, 0, 4, 3, 2, 1};

    for (int c : {-1, 13, 10, 65})
        check(c, {}, {}, "Send 0");
    check('0', {}, enter + close, "FF failed");
    for (uint8_t enabled = 0; enabled < 2; ++enabled) {
        const Bytes set{0xFD, 0xFC, 0xFB, 0xFA, 4, 0, 0xA4, 0, enabled, 0, 4, 3, 2, 1};
        check('0' + enabled, opened + accepted + restarted, enter + set + reboot, "A3 acknowledged");
        check('0' + enabled, opened + rejected + closed, enter + set + close, "A4 failed");
        check('0' + enabled, opened, enter + set + close, "A4 failed");
        check('0' + enabled, opened + accepted, enter + set + reboot + close, "A3 not confirmed");
    }
}
