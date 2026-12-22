#include "../src/LD2450.hpp"
#include "test_assert.hpp"

using namespace esphome::ld245x;

int main() {
    LOG_INFO("default");
    assert(Serial.text == "default");

    Print terminal;
    Debug::setOutput(terminal);
    LOG_INFO_FTS("value=%d", 42);
    LOG_NEWLINE("");
    Debug::raw("raw=%d", 7);
    assert(!terminal.text.empty() && terminal.text.front() == '[');
    assert(terminal.text.find("] [INFO] value=42\r\nraw=7") != std::string::npos);

    // Check calls compiled in the library, including the trace newlines.
    LD2450 radar;
    assert(!radar.rebootModule());
    assert(terminal.text.find("[TRACE]") != std::string::npos);
    assert(terminal.text.find("[INFO] Restarting module") != std::string::npos);
    assert(terminal.text.find("[ERROR]") != std::string::npos);
    assert(Serial.text == "default");

    Debug::setOutput(Serial);
    LOG_INFO(" restored");
    assert(Serial.text == "default restored");
}
