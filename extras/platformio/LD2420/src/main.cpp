// LD2420 on a classic ESP32 Dev Module. This example only listens for reports.
#include <Arduino.h>
#include <HLK-LD245X.h>

using namespace esphome::ld245x;

constexpr int radarRx = 16;  // Connect sensor TX here.
constexpr int radarTx = 17;  // Sensor RX can stay disconnected for this example.
constexpr unsigned long radarBaud = LD2420_SERIAL_SPEED;  // 115200
LD2420 radar;

void setup() {
    Serial.begin(115200);  // USB monitor and radar use separate UARTs.
    Serial1.begin(radarBaud, SERIAL_8N1, radarRx, radarTx);
    radar.begin(Serial1, false);
    Serial.printf("LD2420 | Listening on GPIO%d at %lu baud\n", radarRx, radarBaud);
}

void loop() {
    if (!radar.update()) return;
    const auto target = radar.getTarget(0);
    if (!target.isValid()) {
        Serial.println("OFF");
    } else if (target.d > 0) {
        Serial.printf("ON, distance (cm) = %d\n", target.d);
    } else {
        Serial.println("ON");  // Status mode can send ON before the first Range line.
    }

    // Energy firmware sends 16 readings per frame. Status lines have none.
    // These are raw values, not distances or calibrated power measurements.
    uint16_t energy;
    if (!radar.getGateEnergy(0, energy)) return;
    Serial.print("Gates:");
    for (uint8_t gate = 0; gate < LD2420::GateCount; ++gate) {
        radar.getGateEnergy(gate, energy);
        Serial.printf(" %u", unsigned(energy));
    }
    Serial.println();
}
