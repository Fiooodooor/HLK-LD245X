// LD2450 on a classic ESP32 Dev Module. This example only listens for reports.
#include <Arduino.h>
#include <HLK-LD245X.h>

using namespace esphome::ld245x;

constexpr int radarRx = 16;  // Connect sensor TX here.
constexpr int radarTx = 17;  // Sensor RX can stay disconnected for this example.
constexpr unsigned long radarBaud = LD2450_SERIAL_SPEED;  // 256000
LD2450 radar;

void setup() {
    Serial.begin(115200);  // USB monitor and radar use separate UARTs.
    Serial1.begin(radarBaud, SERIAL_8N1, radarRx, radarTx);
    radar.begin(Serial1, false);
    Serial.printf("LD2450 | Listening on GPIO%d at %lu baud\n", radarRx, radarBaud);
}

void loop() {
    if (!radar.update()) return;  // A timeout is not an empty report.

    if (radar.getNrValidTargets() == 0) {
        Serial.println("No targets");
        return;
    }

    // Slots may have gaps. The slot number is not a permanent person ID.
    for (uint8_t slot = 0; slot < radar.getSensorSupportedTargetCount(); ++slot) {
        const auto target = radar.getTarget(slot);
        if (!target.isValid()) continue;

        // X is lateral position. Y is forward distance from the module.
        Serial.printf("Slot %u | x=%d mm y=%d mm | range=%d mm | %d deg | %d cm/s\n",
                      unsigned(slot), target.x, target.y, target.d, target.angle, target.v);
    }
}
