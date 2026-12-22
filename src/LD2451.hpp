#ifndef __LD2451_hpp
#define __LD2451_hpp

#include "LD245X.hpp"

namespace esphome::ld245x {

/* --------------------------------------------------------------------- */
/*  Concrete sensor implementations                                      */
/* --------------------------------------------------------------------- */
class LD2451 : public LD245X {
public:
    enum class Direction : uint8_t { Away = 0, Approaching = 1, Both = 2 };
    struct Detection {
        uint8_t maxDistanceM;
        Direction direction;
        uint8_t minSpeedKmh;
        uint8_t noTargetDelayS;
    };
    struct Sensitivity {
        uint8_t consecutiveHits;
        uint8_t snrLevel; // 0 selects the firmware default, otherwise 3 through 8.
    };

    LD2451();
    bool setDetection(const Detection& settings);
    bool queryDetection(Detection& settings);
    bool setSensitivity(const Sensitivity& settings);
    bool querySensitivity(Sensitivity& settings);
    bool hasApproachAlarm() const { return approachAlarm; }
    uint8_t getReportedTargetCount() const { return reportedCount; }

    // Receive every record in a verified frame, including those beyond the three cached slots.
    using TargetHandler = void (*)(const RadarTarget& target, void* context);
    void onTarget(TargetHandler handler, void* context = nullptr) {
        targetHandler = handler;
        handlerContext = context;
    }
    void setFactorySetting() override;
    int parseRadarFrame() override;

private:
    bool approachAlarm = false;
    uint8_t reportedCount = 0;
    TargetHandler targetHandler = nullptr;
    void* handlerContext = nullptr;
};

}

#endif
