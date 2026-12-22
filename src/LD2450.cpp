
#include "LD2450.hpp"

namespace esphome::ld245x {

/* --------------------------------------------------------------------- */
/*  Concrete LD2450 implementation                                       */
/* --------------------------------------------------------------------- */
LD2450::LD2450()
    : LD245X(
        SensorModel::LD2450, BaudRate::BAUD_256000,
        LD2450_MAX_SENSOR_TARGETS, LD2450_TARGET_SIZE,
        reinterpret_cast<const uint8_t*>("\xFD\xFC\xFB\xFA"),
        reinterpret_cast<const uint8_t*>("\x04\x03\x02\x01"),
        reinterpret_cast<const uint8_t*>("\xAA\xFF"),
        reinterpret_cast<const uint8_t*>("\x55\xCC")),
      _trackingMode(TrackingMode::MultiTargetTracking),
      _zoneFiltering(ZoneFiltering::Disabled)
{
    setFactorySetting();
}

/* --------------------------------------------------------------------- */
void LD2450::setFactorySetting()
{
    _baudRate = BaudRate::BAUD_256000;
    _bluetoothEnabled = true;
    _trackingMode = TrackingMode::MultiTargetTracking;
    _zoneFiltering = ZoneFiltering::Disabled;
    for (auto& zone : _zones) zone = ZoneCoordinates();
}

int LD2450::parseRadarFrame()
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
    uint16_t objectCount = word(lenBytes[1], lenBytes[0]);

    // 03 00 is part of the fixed LD2450 report header.
    if (objectCount != LD2450_MAX_SENSOR_TARGETS) return -3;
    uint16_t bytesExpected = objectCount * dataTargetSize;
    if (bytesExpected > sizeof(frameBuffer)) return -3;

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
    uint16_t objectCount = word(lenBytes[1], lenBytes[0]);

    // 03 00 is part of the fixed LD2450 report header.
    if (objectCount != LD2450_MAX_SENSOR_TARGETS) return -3;
    uint16_t bytesExpected = objectCount * dataTargetSize;
    if (bytesExpected > sizeof(frameBuffer)) return -3;

    frameBufferBytesRead = rs->readBytes(frameBuffer, bytesExpected);
    if (frameBufferBytesRead != static_cast<int>(bytesExpected)) return -3;

    int seqRead = rs->readBytes(endBuf, frameIndicatorsLen[3]);
    if (seqRead != static_cast<int>(frameIndicatorsLen[3])) return -2;
    if (!matchSequence(endBuf, frameIndicatorsSeq[3], frameIndicatorsLen[3])) return -1;
#endif

    LOG_DEBUG_TS("LD2450:");
    LOG_DEBUG(frameBufferBytesRead);
    LOG_DEBUG(":");

    uint8_t id = 0;
    for (size_t i = 0; i < static_cast<size_t>(frameBufferBytesRead) && id < dataTargetsCount; i += dataTargetSize, ++id) {
        rt[id].setValid(false);
        if (i + dataTargetSize <= static_cast<size_t>(frameBufferBytesRead)) {
            rt[id].setFromRawBytes(frameBuffer + i,
                                   frameBufferBytesRead - static_cast<int>(i),
                                   id);
            LOG_DEBUG(rt[id].format().c_str());
            LOG_DEBUG(" ");
        }
    }
    LOG_DEBUG("\n");
    return id;
}

bool LD2450::setTargetTracking(TrackingMode mode)
{
    LOG_INFO_TS("Setting target tracking... \n");
    if (mode == TrackingMode::SingleTargetTracking) {
        return setSingleTargetTracking();
    } else if (mode == TrackingMode::MultiTargetTracking) {
        return setMultiTargetTracking();
    }
    return false;
}

bool LD2450::setSingleTargetTracking()
{
    LOG_INFO_TS("Setting single-target tracking... \n");
    if (send(LD245X_Commands::SetSingleTarget)) {
        _trackingMode = TrackingMode::SingleTargetTracking;
        return true;
    }
    return false;
}

bool LD2450::setMultiTargetTracking()
{
    LOG_INFO_TS("Setting multi-target tracking... \n");
    if (send(LD245X_Commands::SetMultiTarget)) {
        _trackingMode = TrackingMode::MultiTargetTracking;
        return true;
    }
    return false;
}

bool LD2450::queryTargetTrackingMode()
{
    LOG_INFO_TS("Getting target tracking mode... \n");
    if (!send(LD245X_Commands::QueryTrackingMode) || frameBufferBytesRead < 6) return false;
    const uint16_t mode = word(frameBuffer[5], frameBuffer[4]);
    if (mode != 1 && mode != 2) return false;
    _trackingMode = static_cast<TrackingMode>(mode);
    return true;
}

bool LD2450::queryZoneFilter()
{
    LOG_INFO_TS("Getting zone filtering... \n");
    if (!send(LD245X_Commands::QueryZoneFilter))
        return false;

    // Four ACK bytes, a two-byte mode and three eight-byte zones.
    if (frameBufferBytesRead < 6 + 3 * 8 ||
        word(frameBuffer[5], frameBuffer[4]) > static_cast<uint16_t>(ZoneFiltering::AreaExcluded))
        return false;

    LOG_DEBUG_TS("ZoneFiltering ");
    if (frameBuffer[4] == 0x00) {
        _zoneFiltering = ZoneFiltering::Disabled;
    for (auto& zone : _zones) zone = ZoneCoordinates();
        LOG_DEBUG("Disabled, ");
    }
    else if (frameBuffer[4] == 0x01) {
        _zoneFiltering = ZoneFiltering::AreaOnly;
        LOG_DEBUG("AreaOnly, ");
    }
    else if (frameBuffer[4] == 0x02) {
        _zoneFiltering = ZoneFiltering::AreaExcluded;
        LOG_DEBUG("AreaExcluded, ");
    }
    for (uint8_t i = 0; i < 3; ++i) {
        const uint8_t* zone = frameBuffer + 6 + i * 8;
        _zones[i].x1 = decodeSignedWord(zone[0], zone[1]);
        _zones[i].y1 = decodeSignedWord(zone[2], zone[3]);
        _zones[i].x2 = decodeSignedWord(zone[4], zone[5]);
        _zones[i].y2 = decodeSignedWord(zone[6], zone[7]);
        LOG_DEBUG_F("z%d={x1=%d,y1=%d,x2=%d,y2=%d} ", i+1, _zones[i].x1, _zones[i].y1, _zones[i].x2, _zones[i].y2);
    }
    LOG_DEBUG("\n");
    return true;
}

bool LD2450::setZoneFilter()
{
    return setZoneFilter(_zoneFiltering, _zones[0], _zones[1], _zones[2]);
}

bool LD2450::setZoneFilter(ZoneFiltering zf)
{
    LOG_INFO_TS("Setting zone filtering from internal _zones...\n");
    return setZoneFilter(zf, _zones[0], _zones[1], _zones[2]);
}

bool LD2450::setZoneFilter(ZoneFiltering zf, ZoneCoordinates z1, ZoneCoordinates z2, ZoneCoordinates z3)
{
    LOG_INFO_TS("Setting zone filtering... \n");
    if (zf > ZoneFiltering::AreaExcluded) return false;
    uint8_t payload[26] = {0};
    payload[0] = static_cast<uint8_t>(zf);
    const ZoneCoordinates tmp[3] = {z1, z2, z3};

    auto writeCoordinate = [](uint8_t* data, int16_t value) {
        const uint16_t raw = encodeSignedWord(value);
        data[0] = lowByte(raw);
        data[1] = highByte(raw);
    };
    for (uint8_t i = 0; i < 3; ++i) {
        uint8_t* zone = payload + 2 + i * 8;
        writeCoordinate(zone, tmp[i].x1);
        writeCoordinate(zone + 2, tmp[i].y1);
        writeCoordinate(zone + 4, tmp[i].x2);
        writeCoordinate(zone + 6, tmp[i].y2);
    }

    if (send(LD245X_Commands::SetZoneFilter, payload, sizeof(payload))) {
        _zoneFiltering = zf;
        for(uint8_t i = 0; i < 3; ++i) {
            _zones[i] = tmp[i];
        }
        return true;
    }
    return false;
}

const char* LD2450::getZoneFilter()
{
    const char* mode = "Unknown";
    switch (_zoneFiltering) {
        case ZoneFiltering::Disabled: mode = "Disabled"; break;
        case ZoneFiltering::AreaOnly: mode = "AreaOnly"; break;
        case ZoneFiltering::AreaExcluded: mode = "AreaExcluded"; break;
        default: break;
    }
    size_t used = snprintf(zone_string, sizeof(zone_string), "{\"ZoneFiltering\":\"%s\"", mode);
    for (uint8_t i = 0; i < 3; ++i) {
        const auto& z = _zones[i];
        if (used >= sizeof(zone_string)) return "{}";
        const int written = snprintf(zone_string + used, sizeof(zone_string) - used,
            ",\"z%d\":{\"x1\":%d,\"y1\":%d,\"x2\":%d,\"y2\":%d}", i, z.x1, z.y1, z.x2, z.y2);
        if (written < 0) return "{}";
        used += written;
    }
    if (used + 2 > sizeof(zone_string)) return "{}";
    zone_string[used++] = '}';
    zone_string[used] = '\0';

    LOG_DEBUG_FTS("ZoneFilteringString: %s \n", zone_string);
    return zone_string;
}

}
