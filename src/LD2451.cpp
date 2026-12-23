
#include "LD2451.hpp"

namespace esphome::ld245x {

/* --------------------------------------------------------------------- */
/*  Concrete LD2451 implementation                                       */
/* --------------------------------------------------------------------- */
LD2451::LD2451()
    : LD245X(
        SensorModel::LD2451, BaudRate::BAUD_115200,
        LD2451_MAX_SENSOR_TARGETS, LD2451_TARGET_SIZE,
        reinterpret_cast<const uint8_t*>("\xFD\xFC\xFB\xFA"),
        reinterpret_cast<const uint8_t*>("\x04\x03\x02\x01"),
        reinterpret_cast<const uint8_t*>("\xF4\xF3\xF2\xF1"),
        reinterpret_cast<const uint8_t*>("\xF8\xF7\xF6\xF5"))
{
    setFactorySetting();
}

/* --------------------------------------------------------------------- */
void LD2451::setFactorySetting()
{
    _baudRate = BaudRate::BAUD_115200;
    _bluetoothEnabled = true;
}

namespace {
bool validDetection(const LD2451::Detection& value)
{
    return value.maxDistanceM >= 10 && value.direction <= LD2451::Direction::Both &&
           value.minSpeedKmh <= 120;
}

bool validSensitivity(const LD2451::Sensitivity& value)
{
    return value.consecutiveHits >= 1 && value.consecutiveHits <= 10 &&
           (value.snrLevel == 0 || (value.snrLevel >= 3 && value.snrLevel <= 8));
}
}

bool LD2451::setDetection(const Detection& settings)
{
    if (!validDetection(settings)) return false;
    const uint8_t payload[] = {settings.maxDistanceM, static_cast<uint8_t>(settings.direction),
                               settings.minSpeedKmh, settings.noTargetDelayS};
    return send(LD245X_Commands::SetDetection, payload, sizeof(payload));
}

bool LD2451::queryDetection(Detection& settings)
{
    if (!send(LD245X_Commands::QueryDetection) || frameBufferBytesRead != 8) return false;
    const Detection result{frameBuffer[4], static_cast<Direction>(frameBuffer[5]),
                           frameBuffer[6], frameBuffer[7]};
    if (!validDetection(result)) return false;
    settings = result;
    return true;
}

bool LD2451::setSensitivity(const Sensitivity& settings)
{
    if (!validSensitivity(settings)) return false;
    const uint8_t payload[] = {settings.consecutiveHits, settings.snrLevel, 0, 0};
    return send(LD245X_Commands::SetSensitivity, payload, sizeof(payload));
}

bool LD2451::querySensitivity(Sensitivity& settings)
{
    if (!send(LD245X_Commands::QuerySensitivity) || frameBufferBytesRead != 8 ||
        frameBuffer[6] != 0 || frameBuffer[7] != 0) return false;
    const Sensitivity result{frameBuffer[4], frameBuffer[5]};
    if (!validSensitivity(result)) return false;
    settings = result;
    return true;
}

int LD2451::parseRadarFrame()
{
#if LD245X_USE_CIRCULAR_BUFFER
    // Ensure we have length bytes
    unsigned long start = millis();
    while (rxBuffer.available() < 2 && (millis() - start < 100)) {
        fillRxBuffer();
        delay(1);
    }

    if (rxBuffer.available() < 2) return -4;

    uint8_t lenBytes[2];
    if (rxBuffer.read(lenBytes, 2) != 2) return -4;
    uint16_t bytesExpected = word(lenBytes[1], lenBytes[0]);

    if (bytesExpected != 0 && (bytesExpected < 2 || bytesExpected > sizeof(frameBuffer) ||
        (bytesExpected - 2) % dataTargetSize != 0)) return -4;

    // Drain in chunks so the payload can be larger than the ring.
    start = millis();
    frameBufferBytesRead = 0;
    while (frameBufferBytesRead < bytesExpected || rxBuffer.available() < frameIndicatorsLen[3]) {
        if (millis() - start > 100) return -3;
        if (rxBuffer.isEmpty() || frameBufferBytesRead == bytesExpected) {
            if (!fillRxBuffer()) delay(1);
        }
        const size_t available = rxBuffer.available();
        const size_t remaining = bytesExpected - frameBufferBytesRead;
        frameBufferBytesRead += rxBuffer.read(frameBuffer + frameBufferBytesRead,
                                               available < remaining ? available : remaining);
    }

    // Read and verify footer
    uint8_t endBuf[5] = {};
    const size_t seqRead = rxBuffer.read(endBuf, frameIndicatorsLen[3]);
    if (seqRead != frameIndicatorsLen[3]) return -2;
    if (!matchSequence(endBuf, frameIndicatorsSeq[3], frameIndicatorsLen[3])) return -1;

#else
    // Original implementation
    uint8_t lenBytes[2], endBuf[5] = {};
    if (!rs || rs->readBytes(lenBytes, 2) != 2) return -4;
    uint16_t bytesExpected = word(lenBytes[1], lenBytes[0]);

    if (bytesExpected != 0 && (bytesExpected < 2 || bytesExpected > sizeof(frameBuffer) ||
        (bytesExpected - 2) % dataTargetSize != 0)) return -4;

    frameBufferBytesRead = rs->readBytes(frameBuffer, bytesExpected);
    if (frameBufferBytesRead != bytesExpected) return -3;

    const size_t seqRead = rs->readBytes(endBuf, frameIndicatorsLen[3]);
    if (seqRead != frameIndicatorsLen[3]) return -2;
    if (!matchSequence(endBuf, frameIndicatorsSeq[3], frameIndicatorsLen[3])) return -1;
#endif

    // Some LD2451 units report idle using a zero-length payload.
    // The full footer has been validated in either UART path.
    if (frameBufferBytesRead == 0) {
        approachAlarm = false;
        reportedCount = 0;
        for (uint8_t id = 0; id < dataTargetsCount; ++id) rt[id] = RadarTarget();
        return 0;
    }

    // Two status bytes are followed by one five-byte record per target.
    const uint8_t objectCount = frameBuffer[0];
    if (objectCount != (frameBufferBytesRead - 2) / dataTargetSize || frameBuffer[1] > 1)
        return -4;
    for (uint8_t id = 0; id < objectCount; ++id) {
        if (frameBuffer[2 + id * dataTargetSize + 2] > 1) return -4;
    }

    approachAlarm = frameBuffer[1] != 0;
    reportedCount = objectCount;
    for (uint8_t id = 0; id < objectCount; ++id) {
        RadarTarget target;
        target.setFromRaw5Bytes(frameBuffer + 2 + id * dataTargetSize, dataTargetSize, id);
        if (id < dataTargetsCount) rt[id] = target;
        if (targetHandler) targetHandler(target, handlerContext);
        LOG_DEBUG(target.format());
    }
    for (uint8_t id = objectCount; id < dataTargetsCount; ++id) rt[id] = RadarTarget();
    return objectCount < dataTargetsCount ? objectCount : dataTargetsCount;
}

}
