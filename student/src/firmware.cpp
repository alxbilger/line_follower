// Placeholder so that the project builds. Replace it with your firmware
// class (task 7). Add as many files and folders under student/src/ as you
// need: CMake compiles every .cpp file it finds there (re-run CMake after
// adding one).

#include "fw/firmware.hpp"

namespace {

class DoNothingFirmware final : public fw::Firmware {
public:
    void loop() override {}
};

}  // namespace

std::unique_ptr<fw::Firmware> fw::make_firmware(sim::Board& /*board*/) {
    return std::make_unique<DoNothingFirmware>();
}
