#pragma once
// THE CONTRACT between your firmware and the outside world.
// Do not modify this file: the acceptance tests and tools rely on it.

#include <memory>

namespace sim {
class Board;
}

namespace fw {

// A running firmware. Equivalent of Arduino's setup() + loop().
class Firmware {
public:
    virtual ~Firmware() = default;

    // Called again and again, forever, like Arduino's loop().
    // Must return quickly (no busy waiting), with interrupts enabled.
    virtual void loop() = 0;

protected:
    Firmware() = default;
    Firmware(const Firmware&) = default;
    Firmware& operator=(const Firmware&) = default;
};

// Called once at power-on (the equivalent of setup()). Builds and
// initialises your firmware for the given board.
//
// The board outlives the returned firmware. Destroying the firmware must
// leave the hardware in a safe state (see SPEC.md, "Shutdown").
//
// Heap allocation IS allowed in here, and NOT allowed afterwards.
std::unique_ptr<Firmware> make_firmware(sim::Board& board);

}  // namespace fw
