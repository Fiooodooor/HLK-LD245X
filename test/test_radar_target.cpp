#include "../src/RadarTarget.hpp"
#include "test_assert.hpp"

using namespace esphome::ld245x;

int main() {
    RadarTarget t(nullptr, 0);
    assert(!t.isValid() && t.toJson().empty() && t.format().empty());
    assert(t.toJson(false).find("\"valid\":false") != String::npos);
    const uint8_t stopped[] = {128, 40, 1, 0, 21};
    assert(t.setFromRaw5Bytes(stopped, sizeof(stopped)) == 0);
    assert(t.v == 0 && t.directionByte == 1 && t.snr == 21);
    const uint8_t sample[] = {100, 0, 100, 128, 0, 0, 255, 255};
    assert(t.setFromRawBytes(sample, sizeof(sample)) == 0);
    assert(t.directionByte == 0xFF);
    assert(t.angle == -45 && t.d == 141 && t.isValid());
    assert(t.toJson().find("\"resolution\":65535") != String::npos);
    const uint8_t left[] = {100, 0, 0, 0, 0, 0, 1, 0};
    t.setFromRawBytes(left, sizeof(left));
    assert(t.angle == -90);
    const uint8_t far[] = {255, 255, 255, 255, 0, 0, 1, 0};
    t.setFromRawBytes(far, sizeof(far));
    assert(t.angle == 45 && t.d == INT16_MAX);

    const RadarTarget targets[] = {RadarTarget(), t, RadarTarget(), t};
    const String expected = "[" + t.toJson() + "," + t.toJson() + "]";
    char out[512];
    const int size = static_cast<int>(expected.size()) + 1;
    for (int n = 1; n < size; ++n) {
        memset(out, '#', sizeof(out));
        assert(t.toJsonArray(targets, 4, out, n) < 0);
        assert(out[0] == '\0' && out[n] == '#');
    }
    assert(t.toJsonArray(targets, 4, out, size) == size && out == expected);
    assert(t.toJsonArray(nullptr, 0, out, 3) == 3 && String(out) == "[]");
    assert(t.toJsonArray(nullptr, 1, out, sizeof(out)) < 0);
    assert(t.toJsonArray(targets, 1, out, sizeof(out), false) > 0);
    assert(String(out) == "[" + targets[0].toJson(false) + "]");
    assert(t.format(out, 8) < 0 && !out[0]);
}
