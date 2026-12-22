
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
    rxBuffer.read(lenBytes, 2);
    uint16_t bytesExpected = word(lenBytes[1], lenBytes[0]);

    if (bytesExpected < 2 || bytesExpected > sizeof(frameBuffer) ||
        (bytesExpected - 2) % dataTargetSize != 0) return -4;

    // Wait for complete frame
    start = millis();
    size_t totalExpected = bytesExpected + frameIndicatorsLen[3];
    while (rxBuffer.available() < totalExpected) {
        if (millis() - start > 100) return -3;
        fillRxBuffer();
        delay(1);
    }

    // Read payload
    frameBufferBytesRead = rxBuffer.read(frameBuffer, bytesExpected);
    if (frameBufferBytesRead != static_cast<int>(bytesExpected)) return -3;

    // Read and verify footer
    uint8_t endBuf[5] = {};
    int seqRead = rxBuffer.read(endBuf, frameIndicatorsLen[3]);
    if (seqRead != static_cast<int>(frameIndicatorsLen[3])) return -2;
    if (!matchSequence(endBuf, frameIndicatorsSeq[3], frameIndicatorsLen[3])) return -1;

#else
    // Original implementation
    if (!rs || rs->available() < 2) return -4;

    uint8_t lenBytes[2], endBuf[5] = {};
    lenBytes[0] = rs->read();               // LSB
    lenBytes[1] = rs->read();               // MSB
    uint16_t bytesExpected = word(lenBytes[1], lenBytes[0]);

    if (bytesExpected < 2 || bytesExpected > sizeof(frameBuffer) ||
        (bytesExpected - 2) % dataTargetSize != 0) return -4;

    frameBufferBytesRead = rs->readBytes(frameBuffer, bytesExpected);
    if (frameBufferBytesRead != static_cast<int>(bytesExpected)) return -3;

    int seqRead = rs->readBytes(endBuf, frameIndicatorsLen[3]);
    if (seqRead != static_cast<int>(frameIndicatorsLen[3])) return -2;
    if (!matchSequence(endBuf, frameIndicatorsSeq[3], frameIndicatorsLen[3])) return -1;
#endif

    // Two status bytes are followed by one five-byte record per target.
    const uint8_t objectCount = frameBuffer[0];
    if (objectCount != (frameBufferBytesRead - 2) / dataTargetSize) return -4;
    for (uint8_t id = 0; id < dataTargetsCount; ++id) {
        if (id < objectCount) {
            rt[id].setFromRaw5Bytes(frameBuffer + 2 + id * dataTargetSize, dataTargetSize, id);
            LOG_DEBUG(rt[id].format());
        } else {
            rt[id] = RadarTarget();
        }
    }
    return objectCount < dataTargetsCount ? objectCount : dataTargetsCount;
}

}
