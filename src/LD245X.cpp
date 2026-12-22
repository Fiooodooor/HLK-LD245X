
#include "LD245X.hpp"

namespace esphome::ld245x
{

/* --------------------------------------------------------------------- */
/*  LD245X – base class implementation                                   */
/* --------------------------------------------------------------------- */
LD245X::LD245X(SensorModel sensorModel, BaudRate baudRate,
               uint8_t maxTargetsCount, uint8_t singleTargetSizeInBytes,
               const uint8_t cmdSeqStart[], const uint8_t cmdSeqEnd[],
               const uint8_t dataSeqStart[], const uint8_t dataSeqEnd[])
    : dataTargetsCount(maxTargetsCount > LD245X::MAX_TARGETS ? LD245X::MAX_TARGETS : maxTargetsCount),
      dataTargetSize(singleTargetSizeInBytes),
      _sensorModel(sensorModel),
      _baudRate(baudRate),
      _lastCmd(LD245X_Commands::_Count),
      _bluetoothEnabled(true),
      frameIndicatorsSeq{
        cmdSeqStart,
        cmdSeqEnd,
        dataSeqStart,
        dataSeqEnd
      },
      frameIndicatorsLen{
        static_cast<uint8_t>(strlen(reinterpret_cast<const char*>(cmdSeqStart))),
        static_cast<uint8_t>(strlen(reinterpret_cast<const char*>(cmdSeqEnd))),
        static_cast<uint8_t>(strlen(reinterpret_cast<const char*>(dataSeqStart))),
        static_cast<uint8_t>(strlen(reinterpret_cast<const char*>(dataSeqEnd)))
      }
{
    TRACE_FUNC();
    setNameString();
}
/* --------------------------------------------------------------------- */
void LD245X::begin(SERIAL_TYPE &radarUartStream,
                   bool waitReady)
{
    TRACE_FUNC();
    frameBufferBytesRead = 0;
    rs = &radarUartStream;
    nrValidTargets = 0;
    for (auto& target : rt) target = RadarTarget();
#if LD245X_USE_CIRCULAR_BUFFER
    rxBuffer.clear();
#endif

    if (waitReady && waitForSensorMessage()) {
        LOG_INFO_TS("ld245X, stream available.\n");
    } else if (waitReady) {
        LOG_WARN_TS("ld245X, no stream detected.\n");
    }
}

/* --------------------------------------------------------------------- */
bool LD245X::waitForSensorMessage(bool waitForever)
{
    TRACE_FUNC();
    if (!rs) return false;

    unsigned long start = millis();
    while (waitForever || (millis() - start < 1000)) {
#if LD245X_USE_CIRCULAR_BUFFER
        if (!rxBuffer.isEmpty()) return true;
#endif
        if (rs->available() > 0) return true;
        delay(1);
    }
    return false;
}

/* --------------------------------------------------------------------- */
bool LD245X::update()
{
    // Zero is reserved for command acknowledgements.
    return read() > 0;
}

/* --------------------------------------------------------------------- */
void LD245X::countValidTargets()
{
    nrValidTargets = 0;
    for (uint8_t i = 0; i < dataTargetsCount; ++i)
        if (rt[i].isValid()) ++nrValidTargets;
}

uint8_t LD245X::getNrValidTargets() const
{
    return nrValidTargets;
}

#if LD245X_USE_CIRCULAR_BUFFER
/* --------------------------------------------------------------------- */
size_t LD245X::fillRxBuffer()
{
    if (!rs) return 0;

    const int pending = rs->available();
    if (pending <= 0 || rxBuffer.isFull()) return 0;
    const size_t available = static_cast<size_t>(pending);

    // Limit read size to prevent monopolizing CPU
    size_t toRead = available < rxBuffer.freeSpace() ? available : rxBuffer.freeSpace();
    if (toRead > 128) toRead = 128;  // Max 128 bytes per call

    uint8_t tempBuf[128];
    size_t actualRead = rs->readBytes(tempBuf, toRead);
    size_t written = rxBuffer.write(tempBuf, actualRead);

#if LD245X_ENABLE_PERFORMANCE_STATS
    bytesReceived += static_cast<uint32_t>(written);

    if (written < actualRead) {
        bufferOverruns++;
        LOG_WARN_FTS("RX buffer full, lost %d bytes\n", actualRead - written);
    }
#endif

    return written;
}

/* --------------------------------------------------------------------- */
int LD245X::findFrameHeader(bool& isCommandFrame)
{
    // Search for command frame header first (higher priority)
    int cmdPos = rxBuffer.find(frameIndicatorsSeq[0], frameIndicatorsLen[0]);

    // Search for data frame header
    int dataPos = rxBuffer.find(frameIndicatorsSeq[2], frameIndicatorsLen[2]);

    // Return whichever comes first
    if (cmdPos >= 0 && (dataPos < 0 || cmdPos < dataPos)) {
        isCommandFrame = true;
        return cmdPos;
    }

    if (dataPos >= 0) {
        isCommandFrame = false;
        return dataPos;
    }

    return -1;  // No frame found
}
#endif

/* --------------------------------------------------------------------- */
int LD245X::read(bool waitAvailable)
{
    if (!rs) return -2;

#if LD245X_USE_CIRCULAR_BUFFER
    unsigned long start = millis();
    lastReadTime = start;

    while (millis() - start < 1000) {
        // Fill buffer from serial
        fillRxBuffer();

        if (rxBuffer.available() < 10 && waitAvailable) {
            delay(1);  // Brief delay if waiting
            continue;
        }

        // Try to find a frame header
        bool isCommandFrame = false;
        int headerPos = findFrameHeader(isCommandFrame);

        if (headerPos < 0) {
            // Retain a possible header prefix, even with small RX buffers.
            const size_t longest = frameIndicatorsLen[0] > frameIndicatorsLen[2]
                ? frameIndicatorsLen[0] : frameIndicatorsLen[2];
            if (longest && rxBuffer.available() >= longest) {
                rxBuffer.discard(rxBuffer.available() - longest + 1);
#if LD245X_ENABLE_PERFORMANCE_STATS
                ++syncLosses;
#endif
            }
            if (!waitAvailable) return -1;
            continue;
        }

        // Discard any bytes before the header
        if (headerPos > 0) {
            rxBuffer.discard(headerPos);
#if LD245X_ENABLE_PERFORMANCE_STATS
            ++syncLosses;
#endif
        }

        // Process based on frame type
        if (isCommandFrame) {
            // Discard command header
            rxBuffer.discard(frameIndicatorsLen[0]);
            return readDataCommandAck();
        } else {
            // Discard data header
            rxBuffer.discard(frameIndicatorsLen[2]);
            const int result = parseRadarFrame();
            if (result >= 0) {
                countValidTargets();
#if LD245X_ENABLE_PERFORMANCE_STATS
                framesProcessed++;
#endif
                return 1;
            }
        }
    }

    return -1;
#else
    // Older Stream implementations require writable search patterns.
    char commandHeader[8], dataHeader[8];
    if (frameIndicatorsLen[0] > sizeof(commandHeader) || frameIndicatorsLen[2] > sizeof(dataHeader))
        return -2;
    memcpy(commandHeader, frameIndicatorsSeq[0], frameIndicatorsLen[0]);
    memcpy(dataHeader, frameIndicatorsSeq[2], frameIndicatorsLen[2]);
    unsigned long start = millis();
    while (millis() - start < 1000) {
        if (!rs->available()) {
            if (!waitAvailable) return -1;
            delay(1);
            continue;
        }

        /* Try to locate a command start sequence first */
        if (rs->findUntil(commandHeader, frameIndicatorsLen[0], dataHeader, frameIndicatorsLen[2])) {
            return readDataCommandAck();
        }

        const int result = parseRadarFrame();
        if (result >= 0) {
            countValidTargets();
            return 1;
        }
    }
    return -1;
#endif
}

/* --------------------------------------------------------------------- */
int LD245X::readDataCommandAck()
{
    TRACE_FUNC();
#if LD245X_USE_CIRCULAR_BUFFER
    // Ensure we have at least length bytes available
    unsigned long start = millis();
    while (rxBuffer.available() < 4 && (millis() - start < 500)) {
        fillRxBuffer();
        delay(1);
    }

    if (rxBuffer.available() < 4) return -4;

    uint8_t tmp[2];
    if (rxBuffer.read(tmp, 2) != 2) return -4;
    uint16_t payloadLen = word(tmp[1], tmp[0]);

    if (payloadLen < 4 || payloadLen > sizeof(frameBuffer)) return -3;

    // Wait for full payload
    start = millis();
    while (rxBuffer.available() < payloadLen + frameIndicatorsLen[1]) {
        if (millis() - start > 500) return -5;
        fillRxBuffer();
        delay(1);
    }

    size_t read = rxBuffer.read(frameBuffer, payloadLen);
    if (read != payloadLen) return -3;

    frameBufferBytesRead = read;

    uint8_t endBuf[8] = {};
    const size_t seqRead = rxBuffer.read(endBuf, frameIndicatorsLen[1]);
    if (seqRead != frameIndicatorsLen[1]) return -2;

    if (!matchSequence(endBuf, frameIndicatorsSeq[1], frameIndicatorsLen[1])) return -1;

#else
    // Original implementation
    uint8_t tmp[2];
    if (rs->readBytes(tmp, 2) != 2) return -4;
    uint16_t payloadLen = word(tmp[1], tmp[0]);

    if (payloadLen < 4 || payloadLen > sizeof(frameBuffer)) return -3;

    const size_t read = rs->readBytes(frameBuffer, payloadLen);
    if (read != payloadLen) return -3;

    frameBufferBytesRead = read;

    uint8_t endBuf[8] = {};                     // enough for any seq
    const size_t seqRead = rs->readBytes(endBuf, frameIndicatorsLen[1]);
    if (seqRead != frameIndicatorsLen[1]) return -2;

    if (!matchSequence(endBuf, frameIndicatorsSeq[1], frameIndicatorsLen[1])) return -1;
#endif

    /* ---- ACK interpretation ---- */
    LOG_DEBUG_PRINT_BYTES(frameBuffer, frameBufferBytesRead);
    if (_lastCmd < LD245X_Commands::_Count) {
        if(COMMAND_TABLE[static_cast<uint8_t>(_lastCmd)].cmd_byte == frameBuffer[0] &&
           frameBuffer[1] == 0x01)
        {
            if(frameBuffer[3] == 0x00 && frameBuffer[2] == 0x00) {
              LOG_DEBUG_TS("readCommand: ack=true, result=success\n");
              return 0;
            } else {
              LOG_DEBUG_TS("readCommand: ack=true, result=failed\n");
              return -6; // Matching negative ACK ends this transaction.
            }
        }
    }
    LOG_DEBUG_TS("readCommand: _lastCmd was not set or response is unexpected.\n");
    return -2;
}

/* --------------------------------------------------------------------- */
bool LD245X::send(LD245X_Commands cmd, const uint8_t* payload, size_t payload_len)
{
    TRACE_FUNC();
    if (!rs) {
        LOG_ERROR_TS("Stream UART is a nullpointer.\n");
        return false;
    }

    // LD2420 has a separate command set, even where command IDs overlap.
    if (_sensorModel == SensorModel::LD2420) return false;
    if (_sensorModel == SensorModel::LD2451 &&
        (cmd == LD245X_Commands::SetBluetooth || cmd == LD245X_Commands::QueryMAC)) return false;
    if (cmd >= LD245X_Commands::_Count) {
        LOG_ERROR_FTS("Invalid command enum: %d\n", static_cast<int>(cmd));
        return false;
    }

    const auto& def = COMMAND_TABLE[static_cast<uint8_t>(cmd)];
    if (def.payload_bytes != payload_len) {
        LOG_ERROR_FTS("Command %s payload length mismatch: expected %u, got %zu\n",
                 def.name, def.payload_bytes, payload_len);
        return false;
    }

    if (!sendRawCommand(cmd, payload, payload_len)) {
        return false;
    }

    _lastCmd = cmd;
    unsigned long start = millis();
    while (millis() - start < 1000) {
        const int result = read();
        if (result == 0) return true;
        if (result == -6) return false;
    }
    return false;
}

/* --------------------------------------------------------------------- */
bool LD245X::sendRawCommand(LD245X_Commands cmd, const uint8_t* payload, size_t payload_len)
{
    TRACE_FUNC();

    uint8_t frame[256];
    const size_t overhead = frameIndicatorsLen[0] + 4u + frameIndicatorsLen[1];
    if (!rs || cmd >= LD245X_Commands::_Count || (payload_len && !payload) ||
        overhead > sizeof(frame) || payload_len > sizeof(frame) - overhead) return false;
    const auto& def = COMMAND_TABLE[static_cast<uint8_t>(cmd)];
    size_t pos = 0;

    // Header
    memcpy(&frame[pos], frameIndicatorsSeq[0], frameIndicatorsLen[0]);
    pos += frameIndicatorsLen[0];

    // Length (little-endian)
    frame[pos++] = static_cast<uint8_t>(payload_len + 2);  // +2 for cmd byte + reserved
    frame[pos++] = 0x00;

    // Command byte + reserved
    frame[pos++] = def.cmd_byte;
    frame[pos++] = 0x00;

    // Payload
    if (payload_len > 0) {
        memcpy(&frame[pos], payload, payload_len);
        pos += payload_len;
    }

    // Footer
    memcpy(&frame[pos], frameIndicatorsSeq[1], frameIndicatorsLen[1]);
    pos += frameIndicatorsLen[1];

    LOG_DEBUG_FTS("Sending command %s (%zu bytes), raw bytes: ", def.name, pos);
    LOG_DEBUG_PRINT_BYTES(frame, pos);
    LOG_DEBUG("\n");

    size_t written = rs->write(frame, pos);
    rs->flush();

    return written == pos;
}

/* --------------------------------------------------------------------- */
void LD245X::printTargets() const
{
    LOG_INFO_TS("");
    for (uint8_t i = 0; i < dataTargetsCount; ++i) {
        if (!rt[i].isValid()) continue;
        LOG_INFO(rt[i].format());
        LOG_INFO(" ");
    }
    LOG_INFO("\n");
}
/* --------------------------------------------------------------------- */
void LD245X::setNameString(const char* name)
{
    if(name != nullptr) {
        snprintf(name_string, sizeof(name_string), "%s", name);
    }
    else if(_sensorModel == SensorModel::LD2450) {
        snprintf(name_string, sizeof(name_string),
                 "ld2450_%lu", static_cast<unsigned long>(ObjectCounter::count()));
    }
    else if(_sensorModel == SensorModel::LD2451) {
        snprintf(name_string, sizeof(name_string),
                 "ld2451_%lu", static_cast<unsigned long>(ObjectCounter::count()));
    }
    else if(_sensorModel == SensorModel::LD2420) {
        snprintf(name_string, sizeof(name_string),
                 "ld2420_%lu", static_cast<unsigned long>(ObjectCounter::count()));
    } else {
        snprintf(name_string, sizeof(name_string),
                 "ld245x_%lu", static_cast<unsigned long>(ObjectCounter::count()));
    }
}

/* --------------------------------------------------------------------- */
const char* LD245X::getNameString() const
{
    LOG_DEBUG_FTS("Name string is %s\n", name_string);
    return name_string;
}

/* --------------------------------------------------------------------- */
const char* LD245X::getFirmwareString() const
{
    LOG_DEBUG_FTS("Firmware string is %s\n", firmware_string);
    return firmware_string;
}

/* --------------------------------------------------------------------- */
const char* LD245X::getMacAddressString() const
{
    LOG_DEBUG_FTS("Mac address string is %s\n", mac_string);
    return mac_string;
}

/* --------------------------------------------------------------------- */
/*  Configuration helpers                                                */
/* --------------------------------------------------------------------- */
bool LD245X::beginConfigurationSession()
{
    LOG_INFO_TS("Entering configuration mode... \n");
    const uint8_t payload[] = {0x01, 0x00};
    return send(LD245X_Commands::EnterConfig, payload, sizeof(payload)) && parseConfigurationAck();
}

bool LD245X::parseConfigurationAck()
{
    if (frameBufferBytesRead < 8) return false;
    protocolVersion = word(frameBuffer[5], frameBuffer[4]);
    commandBufferSize = word(frameBuffer[7], frameBuffer[6]);
    return true;
}

/* --------------------------------------------------------------------- */
bool LD245X::endConfigurationSession()
{
    LOG_INFO_TS("Exiting configuration mode... \n");
    return send(LD245X_Commands::ExitConfig);
}

/* --------------------------------------------------------------------- */
bool LD245X::queryFirmwareVersion()
{
    LOG_INFO_TS("Getting firmware version... \n");
    if (!send(LD245X_Commands::QueryFirmwareVersion))
        return false;

    if (frameBufferBytesRead < 12) return false;

    firmwareType = word(frameBuffer[5], frameBuffer[4]);
    snprintf(firmware_string, sizeof(firmware_string),
             "V%X.%02X.%02X%02X%02X%02X",
             frameBuffer[7], frameBuffer[6],
             frameBuffer[11], frameBuffer[10],
             frameBuffer[9], frameBuffer[8]);

    LOG_DEBUG_FTS("Firmware: %s\n", firmware_string);

    return true;
}

/* --------------------------------------------------------------------- */
bool LD245X::setSerialPortBaudRate(BaudRate baudRate)
{
    LOG_INFO_TS("Setting serial port baud rate...\n");
    if (baudRate < BaudRate::BAUD_9600 || baudRate >= BaudRate::Unknown) {
        LOG_ERROR_FTS("Invalid serial port baud rate value %u.\n", static_cast<unsigned>(baudRate));
        return false;
    }
    const uint8_t payload[] = {static_cast<uint8_t>(baudRate), 0x00};
    if (send(LD245X_Commands::SetBaudRate, payload, sizeof(payload))) {
        _baudRate = baudRate;
        LOG_INFO_TS("New serial port baud rate require device reset.\n");
        return true;
    }
    return false;
}

/* --------------------------------------------------------------------- */
bool LD245X::restoreFactorySetting()
{
    LOG_INFO_TS("Restoring factory settings...\n");
    if (send(LD245X_Commands::FactoryReset)) {
        setFactorySetting();
        return true;
    }
    return false;
}

/* --------------------------------------------------------------------- */
bool LD245X::rebootModule()
{
    LOG_INFO_TS("Restarting module...\n");
    return send(LD245X_Commands::Reboot);
}

/* --------------------------------------------------------------------- */
bool LD245X::setBluetoothEnabled(bool enabled)
{
    LOG_INFO_TS("Setting bluetooth state...\n");
    const uint8_t payload[] = {static_cast<uint8_t>(enabled==true?0x01:0x00), 0x00};
    if (!send(LD245X_Commands::SetBluetooth, payload, sizeof(payload))) return false;
    _bluetoothEnabled = enabled;
    return true;
}

/* --------------------------------------------------------------------- */
bool LD245X::queryMacAddress()
{
    LOG_INFO_TS("Getting mac address...\n");
    const uint8_t payload[] = {0x01, 0x00};
    if (!send(LD245X_Commands::QueryMAC, payload, sizeof(payload)) || frameBufferBytesRead < 10)
        return false;

    for (int i = 0; i < 6; ++i) {
        mac_bytes[i] = frameBuffer[4 + i];
    }

    snprintf(mac_string, sizeof(mac_string),
             "%02X:%02X:%02X:%02X:%02X:%02X",
             mac_bytes[0], mac_bytes[1],
             mac_bytes[2], mac_bytes[3],
             mac_bytes[4], mac_bytes[5]);

    LOG_DEBUG_FTS("Mac address %s\n", mac_string);
    return true;
}

}
