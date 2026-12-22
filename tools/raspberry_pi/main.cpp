#include <HLK-LD245X.h>
#include <charconv>
#include <iostream>
#include <string_view>
#include <vector>

using namespace esphome::ld245x;

static void collect(const RadarTarget& target, void* context) {
    static_cast<std::vector<RadarTarget>*>(context)->push_back(target);
}

int main(int argc, char** argv) try {
    if (argc < 3 || argc > 4) {
        std::cerr << "Usage: radar <LD2450|LD2451|LD2420> <serial-port> [baud]\n";
        return 2;
    }
    const std::string_view model(argv[1]);
    LD2450 tracking;
    LD2451 vehicles;
    LD2420 presence;
    LD245X* radar;
    unsigned baud;
    std::vector<RadarTarget> targets;
    if (model == "LD2450") {
        radar = &tracking;
        baud = LD2450_SERIAL_SPEED;
    } else if (model == "LD2451") {
        radar = &vehicles;
        baud = LD2451_SERIAL_SPEED;
        // The callback also receives vehicles beyond the five cached slots.
        vehicles.onTarget(collect, &targets);
    } else if (model == "LD2420") {
        radar = &presence;
        baud = LD2420_SERIAL_SPEED;
    } else {
        std::cerr << "Unknown radar model\n";
        return 2;
    }
    if (argc == 4) {
        const char* end = argv[3] + strlen(argv[3]);
        auto result = std::from_chars(argv[3], end, baud);
        if (result.ec != std::errc{} || result.ptr != end || baud == 0 || baud > 4000000) {
            std::cerr << "Invalid baud rate\n";
            return 2;
        }
    }

    HardwareSerial port(argv[2], baud);
    radar->begin(port, false);
    std::cerr << "Listening on " << argv[2] << " at " << baud << '\n';
    while (std::cout) {
        targets.clear();
        if (!radar->update()) continue;
        if (radar != &vehicles) {
            for (uint8_t i = 0; i < radar->getSensorSupportedTargetCount(); ++i) {
                auto target = radar->getTarget(i);
                if (target.isValid()) targets.push_back(target);
            }
        }
        std::cout << '[';
        for (size_t i = 0; i < targets.size(); ++i) {
            if (i) std::cout << ',';
            std::cout << targets[i].toJson();
        }
        std::cout << ']' << std::endl;
    }
    return 1;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
