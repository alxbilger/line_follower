// Runs the original Arduino firmware (cloned into legacy/) as a fw::Firmware:
// make_firmware() calls its setup(), and Firmware::loop() calls its loop().

#include "Arduino.h"
#include "fw/firmware.hpp"

SerialPort Serial;

namespace legacy_hw {
namespace {
sim::Board* g_board = nullptr;
}
sim::Board& board() { return *g_board; }
void set_board(sim::Board* board) { g_board = board; }
}  // namespace legacy_hw

// Defined in legacy/src/main.cpp.
void setup();
void loop();

namespace {
class LegacyFirmware final : public fw::Firmware {
public:
    explicit LegacyFirmware(sim::Board& board) {
        legacy_hw::set_board(&board);
        setup();
    }
    void loop() override { ::loop(); }
};
}  // namespace

std::unique_ptr<fw::Firmware> fw::make_firmware(sim::Board& board) {
    return std::make_unique<LegacyFirmware>(board);
}
