#if defined(ARDUINO) && ARDUINO >= 100
  #include <Arduino.h>
#else
  #include <WProgram.h>
#endif

#include <LD2451.hpp>
using namespace esphome::ld245x;

#if defined(ARDUINO_ARCH_ESP8266)
// UART1 is TX-only. Use swapped UART0 for the radar and GPIO2 for logs.
#define RADAR_SERIAL Serial
#define LOG_SERIAL Serial1
#else
#define RADAR_SERIAL Serial1
#define LOG_SERIAL Serial
#endif

LD2451 ld2451;

void setup() {
  LOG_SERIAL.begin(115200);
  Debug::setOutput(LOG_SERIAL);
#if defined(ARDUINO_XIAO_ESP32C3)
  RADAR_SERIAL.begin(LD2451_SERIAL_SPEED, SERIAL_8N1, D9, D10);
#elif defined(ARDUINO_ARCH_ESP32)
  // Adapt RX and TX to your board and wiring.
  RADAR_SERIAL.begin(LD2451_SERIAL_SPEED, SERIAL_8N1, 26, 27);
#elif defined(ARDUINO_ARCH_RP2040)
  // Arduino-Pico UART0. USB Serial remains available for logs.
  RADAR_SERIAL.setRX(1);
  RADAR_SERIAL.setTX(0);
  RADAR_SERIAL.setFIFOSize(256);
  RADAR_SERIAL.begin(LD2451_SERIAL_SPEED);
#elif defined(ARDUINO_ARCH_ESP8266)
  RADAR_SERIAL.begin(LD2451_SERIAL_SPEED, SERIAL_8N1);
  RADAR_SERIAL.swap(); // RX GPIO13, TX GPIO15
#else
  RADAR_SERIAL.begin(LD2451_SERIAL_SPEED);
#endif
  RADAR_SERIAL.setTimeout(1000);
  LOG_INFO_FTS("LD2451 waiting for sensor data...\n");
  ld2451.begin(RADAR_SERIAL);

  if (ld2451.beginConfigurationSession()) {
    ld2451.queryFirmwareVersion();
    LD2451::Detection detection;
    LD2451::Sensitivity sensitivity;
    if (ld2451.queryDetection(detection))
      LOG_INFO_FTS("Detection limit: %u m, minimum speed: %u km/h\n",
                   detection.maxDistanceM, detection.minSpeedKmh);
    if (ld2451.querySensitivity(sensitivity))
      LOG_INFO_FTS("Trigger hits: %u, SNR level: %u\n",
                   sensitivity.consecutiveHits, sensitivity.snrLevel);
    ld2451.endConfigurationSession();
  } else {
    LOG_WARN_TS("Configuration unavailable, listening for reports.\n");
  }

  LOG_INFO_FTS("Sensor name: '%s'\n", ld2451.getNameString());
  LOG_INFO_FTS("Firmware value: '%s'\n", ld2451.getFirmwareString());
}

void loop()
{
  if (!ld2451.update()) return;
  if (ld2451.hasApproachAlarm()) LOG_SERIAL.println("Approaching vehicle");
  for (uint8_t i = 0; i < ld2451.getSensorSupportedTargetCount(); ++i) {
    const auto target = ld2451.getTarget(i);
    if (target.isValid()) LOG_SERIAL.println(target.format().c_str());
  }
}
