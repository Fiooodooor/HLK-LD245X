#include "LD2420.hpp"

namespace esphome::ld245x {

/* --------------------------------------------------------------------- */
/*  Concrete LD2420 implementation                                       */
/* --------------------------------------------------------------------- */
LD2420::LD2420()
    : LD245X(
        SensorModel::LD2420, BaudRate::BAUD_115200,
        LD2420_MAX_SENSOR_TARGETS, LD2420_TARGET_SIZE,
        reinterpret_cast<const uint8_t*>("\xFD\xFC\xFB\xFA"),
        reinterpret_cast<const uint8_t*>("\x04\x03\x02\x01"),
        reinterpret_cast<const uint8_t*>("\xF4\xF3\xF2\xF1"),
        reinterpret_cast<const uint8_t*>("\xF8\xF7\xF6\xF5"))
{
    setFactorySetting();
    setNameString("ld2420");
}

/* --------------------------------------------------------------------- */
void LD2420::setFactorySetting()
{
    _baudRate = BaudRate::BAUD_115200;
    _bluetoothEnabled = false;
    ld2420_firmware_string[0] = '\0';
}

/* --------------------------------------------------------------------- */
int LD2420::readReportByte()
{
#if LD245X_USE_CIRCULAR_BUFFER
    if (rxBuffer.isEmpty()) fillRxBuffer();
    uint8_t byte;
    return rxBuffer.read(byte) ? static_cast<int>(byte) : -1;
#else
    return rs->read();
#endif
}

// Simple mode sends separate presence and range lines. A range alone
// cannot turn a previous OFF into a detection.
bool LD2420::parseStatusLine(const char* line)
{
    if (strcmp(line, "OFF") == 0) {
        rt[0] = RadarTarget();
    } else if (strcmp(line, "ON") == 0) {
        rt[0].setValid();
    } else if (strncmp(line, "Range ", 6) == 0 && line[6] && rt[0].isValid()) {
        uint32_t cm = 0;
        for (const char* p = line + 6; *p; ++p) {
            if (*p < '0' || *p > '9') return false;
            cm = cm * 10 + (*p - '0');
            if (cm > INT16_MAX) return false;
        }
        rt[0].d = static_cast<int16_t>(cm);
    } else {
        return false;
    }
    return true;
}

bool LD2420::update()
{
    if (!rs) return false;
    char line[16] = {};
    size_t used = 0;
    uint32_t header = 0;
    const unsigned long start = millis();
    while (millis() - start < 1000) {
        const int byte = readReportByte();
        if (byte < 0) {
            delay(1);
            continue;
        }
        header = (header << 8) | static_cast<uint8_t>(byte);
        if (header == 0xF4F3F2F1UL) {
            used = 0;
            if (parseRadarFrame() < 0) continue;
        } else if (byte == '\n') {
            line[used] = '\0';
            used = 0;
            if (!parseStatusLine(line)) continue;
        } else {
            if (byte == '\r') continue;
            if (byte >= 32 && byte < 127 && used < sizeof(line) - 1)
                line[used++] = static_cast<char>(byte);
            else
                used = 0;
            continue;
        }
        countValidTargets();
#if LD245X_USE_CIRCULAR_BUFFER && LD245X_ENABLE_PERFORMANCE_STATS
        ++framesProcessed;
#endif
        return true;
    }
    return false;
}

int LD2420::parseRadarFrame()
{
    if (!rs) return -1;
    // Energy mode has 35 payload bytes: presence, range and 16 gates.
    const size_t payload = 35;
    const size_t total = 2 + payload + 4;
    const unsigned long start = millis();
    for (size_t pos = 0; pos < total;) {
        if (millis() - start >= 100) return -1;
        const int byte = readReportByte();
        if (byte < 0) {
            delay(1);
            continue;
        }
        frameBuffer[pos++] = static_cast<uint8_t>(byte);
        if (pos == 2 && word(frameBuffer[1], frameBuffer[0]) != payload) return -1;
    }
    if (!matchSequence(frameBuffer + 2 + payload, frameIndicatorsSeq[3], 4)) return -1;
    const uint16_t cm = word(frameBuffer[4], frameBuffer[3]);
    if (frameBuffer[2] > 1 || (frameBuffer[2] && cm > INT16_MAX)) return -1;
    rt[0] = RadarTarget();
    if (frameBuffer[2]) {
        rt[0].setValid();
        rt[0].d = static_cast<int16_t>(cm);
    }
    return frameBuffer[2];
}

/* --------------------------------------------------------------------- */
/* LD2420-specific command functions                                     */
/* --------------------------------------------------------------------- */
bool LD2420::beginConfigurationSession()
{
    LOG_INFO_TS("LD2420: Entering command mode (3-step procedure)...\n");
    const uint8_t openPayload[2] = {0x01, 0x00};

    // Step a) First OPEN (ignore any waveform data)
    if (!sendLD2420Command(0x00FF, openPayload, sizeof(openPayload))) {
        LOG_ERROR_TS("LD2420: First OPEN command failed\n");
        return false;
    }
    delay(100);
    clearSerialBuffer();

    // Step c) Second OPEN + parse response
    if (!sendLD2420Command(0x00FF, openPayload, sizeof(openPayload))) {
        LOG_ERROR_TS("LD2420: Second OPEN command failed\n");
        return false;
    }
    if (readLD2420Response() == 0 && parseConfigurationAck()) {
        LOG_INFO_TS("LD2420: Command mode entered successfully\n");
        return true;
    }
    LOG_ERROR_TS("LD2420: Command mode ACK failed\n");
    return false;
}

/* --------------------------------------------------------------------- */
bool LD2420::endConfigurationSession()
{
    LOG_INFO_TS("LD2420: Exiting command mode...\n");
    if (!sendLD2420Command(0x00FE)) return false;
    return (readLD2420Response() == 0);
}

/* --------------------------------------------------------------------- */
bool LD2420::queryFirmwareVersion()
{
    LOG_INFO_TS("LD2420: Querying firmware version (0x0000)...\n");
    if (!sendLD2420Command(0x0000)) return false;
    if (readLD2420Response() != 0) return false;

    if (frameBufferBytesRead < 6) return false;

    uint16_t retCmd = word(frameBuffer[1], frameBuffer[0]);
    uint16_t retVal = word(frameBuffer[3], frameBuffer[2]);
    if (retCmd != 0x0100 || retVal != 0) return false;

    const size_t strLen = word(frameBuffer[5], frameBuffer[4]);
    const size_t available = frameBufferBytesRead - 6;
    if (!strLen || strLen > available || strLen >= sizeof(ld2420_firmware_string))
        return false;

    // AVR libc does not support a variable precision in printf.
    memcpy(ld2420_firmware_string, frameBuffer + 6, strLen);
    ld2420_firmware_string[strLen] = '\0';
    LOG_INFO_FTS("LD2420 firmware: %s\n", ld2420_firmware_string);

    return true;
}

/* --------------------------------------------------------------------- */
bool LD2420::sendLD2420Command(uint16_t cmd, const uint8_t* payload, size_t payload_len)
{
    if (!rs) {
        LOG_ERROR_TS("LD2420: UART stream is null\n");
        return false;
    }

    uint8_t frame[256];
    // Two four-byte markers, a two-byte length and a two-byte command.
    if (payload_len > sizeof(frame) - 12 || (payload_len && !payload)) return false;
    size_t pos = 0;

    // Header: FD FC FB FA
    memcpy(&frame[pos], frameIndicatorsSeq[0], frameIndicatorsLen[0]);
    pos += frameIndicatorsLen[0];

    // Intra-frame length (little-endian) = 2 (cmd) + payload
    uint16_t intraLen = 2 + static_cast<uint16_t>(payload_len);
    frame[pos++] = intraLen & 0xFF;
    frame[pos++] = (intraLen >> 8) & 0xFF;

    // Command (little-endian)
    frame[pos++] = cmd & 0xFF;
    frame[pos++] = (cmd >> 8) & 0xFF;

    // Payload
    if (payload_len > 0 && payload) {
        memcpy(&frame[pos], payload, payload_len);
        pos += payload_len;
    }

    // Tail: 04 03 02 01
    memcpy(&frame[pos], frameIndicatorsSeq[1], frameIndicatorsLen[1]);
    pos += frameIndicatorsLen[1];

    LOG_DEBUG_FTS("LD2420 send cmd 0x%04X (%zu bytes)\n", cmd, pos);
    size_t written = rs->write(frame, pos);
    rs->flush();
    if (written != pos) return false;
    expectedAck = cmd + 0x0100;
    return true;
}

/* --------------------------------------------------------------------- */
int LD2420::readLD2420Response()
{
    if (!rs) return -2;

#if LD245X_USE_CIRCULAR_BUFFER
    unsigned long start = millis();
    while (millis() - start < 1000) {
        fillRxBuffer();

        int hdrPos = rxBuffer.find(frameIndicatorsSeq[0], frameIndicatorsLen[0]);
        if (hdrPos < 0) {
            // Keep a partial command header while making room for the reply.
            if (rxBuffer.available() >= frameIndicatorsLen[0])
                rxBuffer.discard(rxBuffer.available() - frameIndicatorsLen[0] + 1);
            delay(1);
            continue;
        }

        if (hdrPos > 0)
            rxBuffer.discard(hdrPos);

        if (rxBuffer.available() < static_cast<size_t>(frameIndicatorsLen[0] + 2)) {
            delay(1);
            continue;
        }

        rxBuffer.discard(frameIndicatorsLen[0]);

        uint8_t lenBuf[2];
        if (rxBuffer.read(lenBuf, 2) != 2) return -3;
        uint16_t intraLen = word(lenBuf[1], lenBuf[0]);

        if (intraLen > sizeof(frameBuffer)) return -4;

        // Drain partial payloads to leave room for the rest of the response.
        const unsigned long payloadStart = millis();
        size_t received = 0;
        while (received < intraLen || rxBuffer.available() < frameIndicatorsLen[1]) {
            if (millis() - payloadStart > 500) return -5;
            if (rxBuffer.isEmpty() || received == intraLen) {
                if (!fillRxBuffer()) delay(1);
            }
            const size_t remaining = intraLen - received;
            const size_t available = rxBuffer.available();
            received += rxBuffer.read(frameBuffer + received, available < remaining ? available : remaining);
        }
        frameBufferBytesRead = received;

        uint8_t tail[8] = {};
        const size_t tailRead = rxBuffer.read(tail, frameIndicatorsLen[1]);
        if (tailRead != frameIndicatorsLen[1]) return -6;
        if (!matchSequence(tail, frameIndicatorsSeq[1], frameIndicatorsLen[1])) return -6;

        LOG_DEBUG_PRINT_BYTES(frameBuffer, frameBufferBytesRead);

        if (frameBufferBytesRead < 4) return -7;
        if (word(frameBuffer[1], frameBuffer[0]) != expectedAck) continue;
        return word(frameBuffer[3], frameBuffer[2]) == 0 ? 0 : -8;
    }
    return -1;
#else
    const unsigned long start = millis();
    uint8_t matched = 0;
    while (millis() - start < 1000) {
        const int byte = rs->read();
        if (byte < 0) {
            delay(1);
            continue;
        }
        // A partial FD FC FB FA can be followed immediately by a new FD.
        if (byte == frameIndicatorsSeq[0][matched]) ++matched;
        else matched = byte == frameIndicatorsSeq[0][0] ? 1 : 0;
        if (matched < frameIndicatorsLen[0]) continue;
        matched = 0;

        uint8_t lenBuf[2];
        if (rs->readBytes(lenBuf, 2) != 2) return -3;
        uint16_t intraLen = word(lenBuf[1], lenBuf[0]);

        if (intraLen > sizeof(frameBuffer)) return -4;

        const size_t read = rs->readBytes(frameBuffer, intraLen);
        if (read != intraLen) return -5;
        frameBufferBytesRead = read;

        uint8_t tail[4];
        if (rs->readBytes(tail, 4) != 4 || memcmp(tail, frameIndicatorsSeq[1], 4) != 0) return -6;

        LOG_DEBUG_PRINT_BYTES(frameBuffer, frameBufferBytesRead);

        if (frameBufferBytesRead < 4) return -7;
        if (word(frameBuffer[1], frameBuffer[0]) != expectedAck) continue;
        return word(frameBuffer[3], frameBuffer[2]) == 0 ? 0 : -8;
    }
    return -1;
#endif
}

/* --------------------------------------------------------------------- */
/* Register commands (0x0001 / 0x0002)                                  */
/* --------------------------------------------------------------------- */
bool LD2420::writeRegister(uint16_t chipAddr, const uint16_t* addrDataPairs, uint8_t numPairs)
{
    if (!addrDataPairs || numPairs == 0 || numPairs > 15) return false;
    uint8_t payload[2 + 4 * 15];
    size_t pos = 0;
    payload[pos++] = chipAddr & 0xFF;
    payload[pos++] = (chipAddr >> 8) & 0xFF;
    for (uint8_t i = 0; i < numPairs; ++i) {
        payload[pos++] = addrDataPairs[2 * i] & 0xFF;
        payload[pos++] = (addrDataPairs[2 * i] >> 8) & 0xFF;
        payload[pos++] = addrDataPairs[2 * i + 1] & 0xFF;
        payload[pos++] = (addrDataPairs[2 * i + 1] >> 8) & 0xFF;
    }
    if (!sendLD2420Command(0x0001, payload, pos)) return false;
    return (readLD2420Response() == 0);
}

/* --------------------------------------------------------------------- */
bool LD2420::readRegister(uint16_t chipAddr, const uint16_t* regAddrs, uint8_t numRegs, uint16_t* outData)
{
    if (!regAddrs || !outData || numRegs == 0 || numRegs > 30) return false;
    uint8_t payload[2 + 2 * 30];
    size_t pos = 0;
    payload[pos++] = chipAddr & 0xFF;
    payload[pos++] = (chipAddr >> 8) & 0xFF;
    for (uint8_t i = 0; i < numRegs; ++i) {
        payload[pos++] = regAddrs[i] & 0xFF;
        payload[pos++] = (regAddrs[i] >> 8) & 0xFF;
    }
    if (!sendLD2420Command(0x0002, payload, pos)) return false;
    if (readLD2420Response() != 0) return false;
    if (frameBufferBytesRead < 4u + 2u * numRegs) return false;
    for (uint8_t i = 0; i < numRegs; ++i) {
        outData[i] = word(frameBuffer[5 + 2 * i], frameBuffer[4 + 2 * i]);
    }
    return true;
}

/* --------------------------------------------------------------------- */
/* ABD parameters (0x0007 / 0x0008)                                     */
/* --------------------------------------------------------------------- */
bool LD2420::configureABDParameters(const uint8_t* payload, size_t len)
{
    if (!payload || len == 0) return false;
    if (!sendLD2420Command(0x0007, payload, len)) return false;
    return (readLD2420Response() == 0);
}

/* --------------------------------------------------------------------- */
bool LD2420::readABDParameters(const uint8_t* paramNames, uint8_t numParams, uint8_t* outValues, size_t outLen)
{
    if (!paramNames || !outValues || !numParams || numParams > 32 || outLen < 4 * numParams) return false;
    uint8_t payload[2 * 32];
    size_t pos = 0;
    for (uint8_t i = 0; i < numParams && pos + 2 <= sizeof(payload); ++i) {
        payload[pos++] = paramNames[2 * i];
        payload[pos++] = paramNames[2 * i + 1];
    }
    if (!sendLD2420Command(0x0008, payload, pos)) return false;
    if (readLD2420Response() != 0) return false;
    if (frameBufferBytesRead < 4u + 4u * numParams || outLen < 4 * numParams) return false;
    memcpy(outValues, frameBuffer + 4, 4 * numParams);
    return true;
}

/* --------------------------------------------------------------------- */
/* Serial number (0x0011)                                                */
/* --------------------------------------------------------------------- */
bool LD2420::querySerialNumber()
{
    LOG_INFO_TS("LD2420: Reading serial number (0x0011)...\n");
    if (!sendLD2420Command(0x0011)) return false;
    if (readLD2420Response() != 0) return false;
    LOG_INFO_TS("LD2420: Serial number command succeeded\n");
    return true;
}

/* --------------------------------------------------------------------- */
/* System parameters (0x0012 / 0x0013)                                   */
/* --------------------------------------------------------------------- */
bool LD2420::configureSystemParameters(const uint8_t* payload, size_t len)
{
    if (!payload || len == 0) return false;
    if (!sendLD2420Command(0x0012, payload, len)) return false;
    return (readLD2420Response() == 0);
}

/* --------------------------------------------------------------------- */
bool LD2420::readSystemParameters(const uint8_t* paramNames, uint8_t numParams, uint8_t* outValues, size_t outLen)
{
    if (!paramNames || !outValues || !numParams || numParams > 32 || outLen < 4 * numParams) return false;
    uint8_t payload[2 * 32];
    size_t pos = 0;
    for (uint8_t i = 0; i < numParams && pos + 2 <= sizeof(payload); ++i) {
        payload[pos++] = paramNames[2 * i];
        payload[pos++] = paramNames[2 * i + 1];
    }
    if (!sendLD2420Command(0x0013, payload, pos)) return false;
    if (readLD2420Response() != 0) return false;
    if (frameBufferBytesRead < 4u + 4u * numParams || outLen < 4 * numParams) return false;
    memcpy(outValues, frameBuffer + 4, 4 * numParams);
    return true;
}

/* --------------------------------------------------------------------- */
/* Factory test mode commands                                            */
/* --------------------------------------------------------------------- */
bool LD2420::enterFactoryTestMode()
{
    LOG_INFO_TS("LD2420: Entering factory test mode (0x0024)...\n");
    if (!sendLD2420Command(0x0024)) return false;
    return (readLD2420Response() == 0);
}

/* --------------------------------------------------------------------- */
bool LD2420::exitFactoryTestMode()
{
    LOG_INFO_TS("LD2420: Exiting factory test mode (0x0025)...\n");
    if (!sendLD2420Command(0x0025)) return false;
    return (readLD2420Response() == 0);
}

/* --------------------------------------------------------------------- */
bool LD2420::sendFactoryTestResults(const uint8_t* payload, size_t len)
{
    if (!payload || len == 0) return false;
    if (!sendLD2420Command(0x0026, payload, len)) return false;
    return (readLD2420Response() == 0);
}

/* --------------------------------------------------------------------- */
/* Custom commands (0x0060–0x00A0)                                       */
/* --------------------------------------------------------------------- */
bool LD2420::sendCustomCommand(uint16_t cmd, const uint8_t* payload, size_t payload_len)
{
    if (cmd < 0x0060 || cmd > 0x00A0) {
        LOG_ERROR_FTS("LD2420: Custom command 0x%04X out of allowed range\n", cmd);
        return false;
    }
    return sendLD2420Command(cmd, payload, payload_len) && (readLD2420Response() == 0);
}

/* --------------------------------------------------------------------- */

/* --------------------------------------------------------------------- */
void LD2420::clearSerialBuffer()
{
#if LD245X_USE_CIRCULAR_BUFFER
    rxBuffer.clear();
#endif
    const int pending = rs ? rs->available() : 0;
    for (int i = 0; i < pending; ++i) rs->read();
}

}  // namespace esphome::ld245x
