#if defined(ARDUINO) && ARDUINO >= 100
  #include <Arduino.h>
#else
  #include <WProgram.h>
#endif

#include <LD2420.hpp>
using namespace esphome::ld245x;

#if defined(ARDUINO_ARCH_ESP8266)
// UART1 is TX-only. Use swapped UART0 for the radar and GPIO2 for logs.
#define RADAR_SERIAL Serial
#define LOG_SERIAL Serial1
#else
#define RADAR_SERIAL Serial1
#define LOG_SERIAL Serial
#endif

LD2420 ld2420;

void setup() {
  LOG_SERIAL.begin(115200);
  Debug::setOutput(LOG_SERIAL);
#if defined(ARDUINO_XIAO_ESP32C3)
  RADAR_SERIAL.begin(LD2420_SERIAL_SPEED, SERIAL_8N1, D9, D10);
#elif defined(ARDUINO_ARCH_ESP32)
  // Adapt RX and TX to your board and wiring.
  RADAR_SERIAL.begin(LD2420_SERIAL_SPEED, SERIAL_8N1, 16, 17);
#elif defined(ARDUINO_ARCH_RP2040)
  // Arduino-Pico UART0. USB Serial remains available for logs.
  RADAR_SERIAL.setRX(1);
  RADAR_SERIAL.setTX(0);
  RADAR_SERIAL.setFIFOSize(256);
  RADAR_SERIAL.begin(LD2420_SERIAL_SPEED);
#elif defined(ARDUINO_ARCH_ESP8266)
  RADAR_SERIAL.begin(LD2420_SERIAL_SPEED, SERIAL_8N1);
  RADAR_SERIAL.swap(); // RX GPIO13, TX GPIO15
#else
  RADAR_SERIAL.begin(LD2420_SERIAL_SPEED);
#endif
  RADAR_SERIAL.setTimeout(1000);
  LOG_INFO_FTS("LD2420 waiting for sensor data...\n");
  ld2420.begin(RADAR_SERIAL);

  if (ld2420.beginConfigurationSession()) {
    ld2420.queryFirmwareVersion();
    ld2420.querySerialNumber();
    ld2420.endConfigurationSession();
  } else {
    LOG_WARN_TS("Configuration unavailable, listening for reports.\n");
  }

  LOG_INFO_FTS("Sensor name: '%s'\n", ld2420.getNameString());
  LOG_INFO_FTS("Firmware value: '%s'\n", ld2420.getLD2420FirmwareString());
}

void loop()
{
  if (!ld2420.update()) return;
  uint16_t energy;
  if (ld2420.getGateEnergy(0, energy)) {
    LOG_SERIAL.print("Gates: ");
    LOG_SERIAL.print(energy);
    for (uint8_t gate = 1; gate < LD2420::GateCount; ++gate) {
      ld2420.getGateEnergy(gate, energy);
      LOG_SERIAL.print(' ');
      LOG_SERIAL.print(energy);
    }
    LOG_SERIAL.println();
  }
  const auto target = ld2420.getTarget(0);
  if (!target.isValid()) {
    LOG_SERIAL.println("OFF");
  } else {
    LOG_SERIAL.print("ON, distance (cm) = ");
    LOG_SERIAL.println(target.d);
  }
}
