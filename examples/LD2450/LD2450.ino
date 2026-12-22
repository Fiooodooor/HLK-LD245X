#if defined(ARDUINO) && ARDUINO >= 100
  #include <Arduino.h>
#else
  #include <WProgram.h>
#endif

#include <LD2450.hpp>
using namespace esphome::ld245x;

#if defined(ARDUINO_ARCH_ESP8266)
// UART1 is TX-only. Use swapped UART0 for the radar and GPIO2 for logs.
#define RADAR_SERIAL Serial
#define LOG_SERIAL Serial1
#else
#define RADAR_SERIAL Serial1
#define LOG_SERIAL Serial
#endif

LD2450 ld2450;

void setup() {
  LOG_SERIAL.begin(115200);
  Debug::setOutput(LOG_SERIAL);
#if defined(ARDUINO_XIAO_ESP32C3)
  RADAR_SERIAL.begin(LD2450_SERIAL_SPEED, SERIAL_8N1, D9, D10);
#elif defined(ARDUINO_ARCH_ESP32)
  // Adapt RX and TX to your board and wiring.
  RADAR_SERIAL.begin(LD2450_SERIAL_SPEED, SERIAL_8N1, 16, 17);
#elif defined(ARDUINO_ARCH_RP2040)
  // Arduino-Pico UART0. USB Serial remains available for logs.
  RADAR_SERIAL.setRX(1);
  RADAR_SERIAL.setTX(0);
  RADAR_SERIAL.setFIFOSize(256);
  RADAR_SERIAL.begin(LD2450_SERIAL_SPEED);
#elif defined(ARDUINO_ARCH_ESP8266)
  RADAR_SERIAL.begin(LD2450_SERIAL_SPEED, SERIAL_8N1);
  RADAR_SERIAL.swap(); // RX GPIO13, TX GPIO15
#else
  RADAR_SERIAL.begin(LD2450_SERIAL_SPEED);
#endif
  RADAR_SERIAL.setTimeout(1000);
  LOG_INFO_FTS("LD2450 waiting for sensor data...\n");
  ld2450.begin(RADAR_SERIAL);

  if (ld2450.beginConfigurationSession()) {
    ld2450.setMultiTargetTracking();
    ld2450.queryTargetTrackingMode();
    ld2450.queryFirmwareVersion();
    ld2450.queryMacAddress();
    ld2450.queryZoneFilter();
    ld2450.endConfigurationSession();
  } else {
    LOG_WARN_TS("Configuration unavailable, listening for reports.\n");
  }

  LOG_INFO_FTS("Sensor name: '%s'\n", ld2450.getNameString());
  LOG_INFO_FTS("Zone filter: '%s'\n", ld2450.getZoneFilter());
  LOG_INFO_FTS("Firmware value: '%s'\n", ld2450.getFirmwareString());
  LOG_INFO_FTS("MacAddress value: '%s'\n", ld2450.getMacAddressString());
}

void loop()
{
  if (!ld2450.update()) return;
  for (uint8_t i = 0; i < ld2450.getSensorSupportedTargetCount(); ++i) {
    const auto target = ld2450.getTarget(i);
    if (target.isValid()) LOG_SERIAL.println(target.format().c_str());
  }
}
