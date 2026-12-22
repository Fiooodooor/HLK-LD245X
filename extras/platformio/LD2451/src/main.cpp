// LD2451 on a classic ESP32 Dev Module. This example only listens for reports.
#include <Arduino.h>
#include <HLK-LD245X.h>

using namespace esphome::ld245x;

constexpr int radarRx = 26;  // Connect sensor TX here.
constexpr int radarTx = 27;  // Sensor RX can stay disconnected for this example.
constexpr unsigned long radarBaud = LD2451_SERIAL_SPEED;  // 115200
LD2451 radar;

RadarTarget nearest;
bool haveApproach = false;

// Keep the callback short. Copy the best observation while the frame is parsed.
void observe(const RadarTarget& vehicle, void*) {
    if (vehicle.v > 0 && (!haveApproach || vehicle.d < nearest.d)) {
        nearest = vehicle;
        haveApproach = true;
    }
}

void setup() {
    Serial.begin(115200);  // USB monitor and radar use separate UARTs.
    Serial1.begin(radarBaud, SERIAL_8N1, radarRx, radarTx);
    radar.onTarget(observe);
    radar.begin(Serial1, false);
    Serial.printf("LD2451 | Listening on GPIO%d at %lu baud\n", radarRx, radarBaud);
}

void loop() {
    haveApproach = false;
    if (!radar.update()) return;

    Serial.printf("Vehicles: %u | Approach alarm: %s",
                  unsigned(radar.getReportedTargetCount()),
                  radar.hasApproachAlarm() ? "on" : "off");
    // The alarm is reported by the sensor, independently of our selection.
    if (haveApproach) {
        Serial.printf(" | Nearest approaching: %d m at %d km/h | %d deg | SNR %u",
                      nearest.d, nearest.v, nearest.angle, unsigned(nearest.snr));
    }
    Serial.println();
}
