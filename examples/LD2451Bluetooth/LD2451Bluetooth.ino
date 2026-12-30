// LD2451 V1.13.25070114, using the public API in HLK-LD245X 1.0.2.
// Use a board with a separate bidirectional console and radar UART.
// Connect radar TX to MCU RX, radar RX to MCU TX, and share ground.
// A command changes a persistent setting and restarts the radar.
#include <Arduino.h>
#include <LD2451.hpp>

using namespace esphome::ld245x;

LD2451 radar;

void closeSession() {
  if (!radar.endConfigurationSession()) {
    Serial.println("FE not confirmed. Check for radar reports.");
  }
}

void applyBluetooth(bool enabled) {
  if (!radar.beginConfigurationSession()) {
    Serial.println("FF failed. No Bluetooth command sent.");
    closeSession();  // A lost OPEN reply can leave the session active.
    return;
  }
  if (!radar.setBluetoothEnabled(enabled)) {
    Serial.println("A4 failed. Bluetooth state unknown.");
    closeSession();
    return;
  }
  Serial.println("A4 acknowledged.");

  // A3 must be sent inside the session on the tested firmware.
  // A successful restart ends the session. Do not send FE before A3.
  if (!radar.rebootModule()) {
    Serial.println("A3 not confirmed. Check UART and scan again before retrying.");
    delay(3000);
    closeSession();  // Best effort if the module did not restart.
    return;
  }
  Serial.println("A3 acknowledged. Check fresh BLE advertisements after boot.");
  delay(3000);
}

void setup() {
  Serial.begin(115200);
#if defined(ARDUINO_XIAO_ESP32C3)
  Serial1.begin(LD2451_SERIAL_SPEED, SERIAL_8N1, D9, D10);
#elif defined(ARDUINO_ARCH_ESP32)
  Serial1.begin(LD2451_SERIAL_SPEED, SERIAL_8N1, 26, 27);  // RX, TX
#elif defined(ARDUINO_ARCH_RP2040)
  Serial1.setRX(1);
  Serial1.setTX(0);
  Serial1.begin(LD2451_SERIAL_SPEED);
#else
  Serial1.begin(LD2451_SERIAL_SPEED);  // Mega RX1 19, TX1 18
#endif
  radar.begin(Serial1, false);
  Serial.println("Send 0 for BLE off or 1 for on. Each command reboots the radar.");
}

void loop() {
  if (Serial.available()) {
    const int c = Serial.read();
    if (c == '0' || c == '1') applyBluetooth(c == '1');
  }
  if (Serial1.available()) radar.update();
}
