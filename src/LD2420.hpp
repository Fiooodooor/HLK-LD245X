#ifndef __LD2420_hpp
#define __LD2420_hpp

#include "LD245X.hpp"

namespace esphome::ld245x {

// LD2420 specific constants
#define LD2420_MAX_SENSOR_TARGETS 1
#define LD2420_TARGET_SIZE 8
#define LD2420_SERIAL_BUFFER 256
#define LD2420_SERIAL_SPEED 115200

/* --------------------------------------------------------------------- */
/*  Concrete sensor implementation for LD2420                            */
/* --------------------------------------------------------------------- */
class LD2420 : public LD245X {
public:
    enum class OutputMode : uint8_t { DebugMap = 0, Energy = 4, Status = 0x64 };
    struct FactoryInfo {
        uint16_t boardModel, chipCount, channelCount, dataType;
        uint16_t fftSize, chirpsPerFrame, downsampling;
    };
    static constexpr size_t MapPoints = 20 * 16;
    static constexpr uint8_t GateCount = 16;

    LD2420();
    bool rebootModule() override;
    bool setOutputMode(OutputMode mode);
    bool queryOutputMode(OutputMode& mode);
    bool setABDParameter(uint16_t name, uint32_t value);
    bool queryABDParameter(uint16_t name, uint32_t& value);
    bool setSystemParameter(uint16_t name, uint32_t value);
    bool querySystemParameter(uint16_t name, uint32_t& value);
    bool getGateEnergy(uint8_t gate, uint16_t& energy) const;
    // The caller supplies 320 words. Discard all samples if validation fails.
    bool readDebugMap(uint32_t* samples, size_t count);
    uint16_t getModuleId() const { return moduleId; }
    uint32_t getSerialNumber() const { return serialNumber; }
    const FactoryInfo& getFactoryInfo() const { return factoryInfo; }
    void setFactorySetting() override;
    bool update() override;
    int parseRadarFrame() override;

    // === LD2420-specific command-mode functions (official spec) ===
    bool beginConfigurationSession() override;           // Open command mode (3-step procedure)
    bool endConfigurationSession() override;             // Disable command mode

    bool queryFirmwareVersion() override;                // 0x0000 Read version

    // Register access (0x0001 / 0x0002)
    bool writeRegister(uint16_t chipAddr, const uint16_t* addrDataPairs, uint8_t numPairs);
    bool readRegister(uint16_t chipAddr, const uint16_t* regAddrs, uint8_t numRegs, uint16_t* outData);

    // ABD parameters (0x0007 / 0x0008)
    bool configureABDParameters(const uint8_t* payload, size_t len);
    bool readABDParameters(const uint8_t* paramNames, uint8_t numParams, uint8_t* outValues, size_t outLen);

    // Serial number (0x0011)
    bool querySerialNumber();

    // System parameters (0x0012 / 0x0013)
    bool configureSystemParameters(const uint8_t* payload, size_t len);
    bool readSystemParameters(const uint8_t* paramNames, uint8_t numParams, uint8_t* outValues, size_t outLen);

    // Factory test mode (0x0024 / 0x0025 / 0x0026)
    bool enterFactoryTestMode();
    bool exitFactoryTestMode();
    bool sendFactoryTestResults(const uint8_t* payload, size_t len);

    // Custom command range (0x0060–0x00A0)
    bool sendCustomCommand(uint16_t cmd, const uint8_t* payload = nullptr, size_t payload_len = 0);

    // Optional vendor extensions with caller-defined payloads and standard ACK status.
    bool readExtension(uint16_t cmd, const uint8_t* payload, size_t len,
                       uint8_t* result, size_t capacity, size_t& received);

    const char* getFirmwareString() const override { return ld2420_firmware_string; }
    const char* getLD2420FirmwareString() const { return this->ld2420_firmware_string; }

private:
    int readReportByte();
    bool parseStatusLine(const char* line);
    bool sendLD2420Command(uint16_t cmd, const uint8_t* payload = nullptr, size_t payload_len = 0);
    int readLD2420Response();
    void clearSerialBuffer();

    bool readMapPayload(uint32_t* samples);
    bool matchesAck() const;
    size_t frameLimit() const;
    bool writeRecords(uint16_t command, const uint8_t* payload, size_t len, size_t width);
    bool readParameters(uint16_t command, const uint8_t* names, uint8_t count,
                        uint8_t* out, size_t capacity);
    uint16_t expectedAck = 0;
    uint16_t moduleId = 0;
    uint32_t serialNumber = 0;
    FactoryInfo factoryInfo{};
    uint16_t gateEnergy[GateCount] = {};
    bool energyAvailable = false;
    char ld2420_firmware_string[32] = {'\0'};
};

}  // namespace esphome::ld245x

#endif
