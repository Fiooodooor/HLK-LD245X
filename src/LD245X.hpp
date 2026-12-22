#ifndef __LD245X_hpp
#define __LD245X_hpp

#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ARDUINO_ARCH_AVR) || defined(FORCE_HARDWARE_SERIAL) || defined(ARDUINO_ARCH_RP2040)
  #include <HardwareSerial.h>
  #define SERIAL_TYPE HardwareSerial
#else
  #include <SoftwareSerial.h>
  #define SERIAL_TYPE SoftwareSerial
#endif

#include "RadarTarget.hpp"
#include "Debug.hpp"
#include "LD245X_Config.h"

#if LD245X_USE_CIRCULAR_BUFFER
#include "CircularBuffer.hpp"
#endif

namespace esphome::ld245x {

#define LD2450_RADAR_MAX_RANGE 5000  // mm (5 meters)
#define LD2450_MAX_SENSOR_TARGETS 3
#define LD2450_TARGET_SIZE 8
#define LD2450_SERIAL_BUFFER 256
#define LD2450_SERIAL_SPEED 256000
#define LD2450_DEFAULT_RETRY_COUNT_FOR_WAIT_FOR_MSG 1000

#define LD2451_RADAR_MAX_RANGE 100 // m
#define LD2451_MAX_SENSOR_TARGETS 5
#define LD2451_TARGET_SIZE 5
#define LD2451_SERIAL_BUFFER 256
#define LD2451_SERIAL_SPEED 115200
#define LD2451_DEFAULT_RETRY_COUNT_FOR_WAIT_FOR_MSG 1000

enum class LD245X_Commands : uint8_t {
    EnterConfig           = 0,
    ExitConfig,
    SetSingleTarget,
    SetMultiTarget,
    QueryTrackingMode,
    QueryFirmwareVersion,
    SetBaudRate,
    FactoryReset,
    Reboot,
    SetBluetooth,
    QueryMAC,
    QueryZoneFilter,
    SetZoneFilter,
    SetDetection,
    QueryDetection,
    SetSensitivity,
    QuerySensitivity,
    _Count
};

struct CommandDef {
    const char* name;
    uint8_t     cmd_byte;
    uint8_t     payload_bytes;  // excluding cmd byte & reserved
};

static constexpr CommandDef COMMAND_TABLE[] = {
    { "EnterConfig",         0xFF, 2 },
    { "ExitConfig",          0xFE, 0 },
    { "SetSingleTarget",     0x80, 0 },
    { "SetMultiTarget",      0x90, 0 },
    { "QueryTrackingMode",   0x91, 0 },
    { "QueryFirmwareVersion",0xA0, 0 },
    { "SetBaudRate",         0xA1, 2 },
    { "FactoryReset",        0xA2, 0 },
    { "Reboot",              0xA3, 0 },
    { "SetBluetooth",        0xA4, 2 },
    { "QueryMAC",            0xA5, 2 },
    { "QueryZoneFilter",     0xC1, 0 },
    { "SetZoneFilter",       0xC2, 26 },
    { "SetDetection",        0x02, 4 },
    { "QueryDetection",      0x12, 0 },
    { "SetSensitivity",      0x03, 4 },
    { "QuerySensitivity",    0x13, 0 },
};

enum class SensorModel : uint8_t {
    LD2450 = 0,
    LD2451 = 1,
    Unknown = 2,
    LD2420 = 3
};

enum class BaudRate : uint8_t
{
    BAUD_9600 = 0x01,
    BAUD_19200 = 0x02,
    BAUD_38400 = 0x03,
    BAUD_57600 = 0x04,
    BAUD_115200 = 0x05,
    BAUD_230400 = 0x06,
    BAUD_256000 = 0x07,
    BAUD_460800 = 0x08,
    Unknown
};

/* --------------------------------------------------------------------- */
class LD245X : public ObjectCounter<LD245X>
{
public:
    /* ----- ctor ------------------------------------------------------ */
    LD245X() : LD245X(SensorModel::LD2450) { };
    LD245X(SensorModel sensorModel, BaudRate baudRate=BaudRate::BAUD_256000,
           uint8_t maxTargetsCount=LD2450_MAX_SENSOR_TARGETS,
           uint8_t singleTargetSizeInBytes=LD2450_TARGET_SIZE,
           const uint8_t cmdSeqStart[]=reinterpret_cast<const uint8_t*>("\xFD\xFC\xFB\xFA"),
           const uint8_t cmdSeqEnd[]=reinterpret_cast<const uint8_t*>("\x04\x03\x02\x01"),
           const uint8_t dataSeqStart[]=reinterpret_cast<const uint8_t*>("\xAA\xFF"),
           const uint8_t dataSeqEnd[]=reinterpret_cast<const uint8_t*>("\x55\xCC"));

    virtual ~LD245X() = default;

    /* ----- public API ------------------------------------------------ */
    void  begin(SERIAL_TYPE &radarStream, bool waitReady = true);
    bool  waitForSensorMessage(bool waitForever = false);

    virtual bool update();
    uint8_t getNrValidTargets() const;

    RadarTarget getTarget(uint8_t target_id) const { return (target_id < getSensorSupportedTargetCount()) ? rt[target_id] : RadarTarget(); }
    uint8_t    getSensorSupportedTargetCount() const { return dataTargetsCount; }
    void  printTargets() const;

    const char* getNameString() const;
    virtual const char* getFirmwareString() const;
    uint16_t getFirmwareType() const { return firmwareType; }
    uint16_t getProtocolVersion() const { return protocolVersion; }
    uint16_t getCommandBufferSize() const { return commandBufferSize; }
    const char* getMacAddressString() const;

    /* ----- configuration helpers ------------------------------------- */
    virtual bool beginConfigurationSession();
    virtual bool endConfigurationSession();
    virtual bool queryFirmwareVersion();
    bool setSerialPortBaudRate(BaudRate baudRate);
    bool restoreFactorySetting();
    virtual bool rebootModule();
    bool setBluetoothEnabled(bool enabled=true);
    bool queryMacAddress();

    // Zone commands use two's complement. Live targets use RadarTarget::decodeSignedMag.
    static inline uint16_t encodeSignedWord(int16_t value)
    {
        // Conversion to unsigned is modulo 2^16, including INT16_MIN on AVR.
        return static_cast<uint16_t>(value);
    }

    static inline int16_t decodeSignedWord(uint8_t low, uint8_t high)
    {
        const uint16_t raw = word(high, low);
        // Keep the conversion in range even on targets with 16-bit int.
        if (raw > INT16_MAX)
            return static_cast<int16_t>(static_cast<int32_t>(raw) - 65536L);
        return static_cast<int16_t>(raw);
    }

    /* ----- virtual data parser --------------------------------------- */
    virtual void setFactorySetting() = 0;
    virtual int parseRadarFrame() = 0;

protected:
    int   read(bool waitAvailable=true);
    bool  send(LD245X_Commands cmd, const uint8_t* payload = nullptr, size_t payload_len = 0);
    bool  sendRawCommand(LD245X_Commands cmd, const uint8_t* payload = nullptr, size_t payload_len = 0);
    void  setNameString(const char* name = nullptr);

    static constexpr uint8_t MAX_TARGETS = LD2451_MAX_SENSOR_TARGETS;

    /* ----- data ------------------------------------------------------ */
    Stream* rs = nullptr;
    RadarTarget rt[MAX_TARGETS];
    uint8_t nrValidTargets = 0;
    const uint8_t dataTargetsCount;
    const uint8_t dataTargetSize;
    SensorModel _sensorModel = SensorModel::Unknown;
    BaudRate _baudRate = BaudRate::BAUD_256000;
    LD245X_Commands _lastCmd = LD245X_Commands::_Count;
    bool _bluetoothEnabled = true;

    size_t frameBufferBytesRead = 0;

    char name_string[20]     = {'\0'};
    char firmware_string[20] = {'\0'};
    uint16_t firmwareType = 0;
    uint16_t protocolVersion = 0;
    uint16_t commandBufferSize = 0;
    bool parseConfigurationAck();
    uint8_t mac_bytes[6]     = {0};
    char    mac_string[18]   = {'\0'};

    uint8_t frameBuffer[512] = {'\0'};

    /* ----- sequence buffers (copied in ctor) -------------------------- */
    const uint8_t* frameIndicatorsSeq[4];
    const uint8_t  frameIndicatorsLen[4];

    /* ----- circular buffer support ----------------------------------- */
#if LD245X_USE_CIRCULAR_BUFFER
    CircularBuffer<uint8_t, LD245X_RX_BUFFER_SIZE> rxBuffer;
    unsigned long lastReadTime = 0;

    // Performance statistics
#if LD245X_ENABLE_PERFORMANCE_STATS
    uint32_t bytesReceived = 0;
    uint32_t framesProcessed = 0;
    uint32_t bufferOverruns = 0;
    uint32_t syncLosses = 0;
#endif

    // Helper methods for circular buffer
    size_t fillRxBuffer();
    int findFrameHeader(bool& isCommandFrame);
#endif

    /* ----- helpers --------------------------------------------------- */
    void countValidTargets();
    int  readDataCommandAck();
    inline bool matchSequence(const uint8_t* data, const uint8_t* seq, size_t len) const {
        return memcmp(data, seq, len) == 0;
    }

    /* ----- performance getters --------------------------------------- */
#if LD245X_USE_CIRCULAR_BUFFER && LD245X_ENABLE_PERFORMANCE_STATS
public:
    uint32_t getBytesReceived() const { return bytesReceived; }
    uint32_t getFramesProcessed() const { return framesProcessed; }
    uint32_t getBufferOverruns() const { return bufferOverruns; }
    uint32_t getSyncLosses() const { return syncLosses; }
    size_t getRxBufferUsage() const { return rxBuffer.available(); }
    size_t getRxBufferCapacity() const { return rxBuffer.capacity(); }
    void resetPerformanceStats() {
        bytesReceived = 0;
        framesProcessed = 0;
        bufferOverruns = 0;
        syncLosses = 0;
        rxBuffer.resetStats();
    }
protected:
#endif

};

}

#endif
