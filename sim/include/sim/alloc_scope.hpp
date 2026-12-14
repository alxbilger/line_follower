#pragma once
// Internal: lets the test kit tell simulator allocations apart from
// firmware allocations. Not for firmware use.

#include <utility>

namespace sim::detail {

// > 0 while simulator code is running (its allocations are not counted).
inline int sim_code_depth = 0;

struct SimCode {
    SimCode() noexcept { ++sim_code_depth; }
    ~SimCode() { --sim_code_depth; }
    SimCode(const SimCode&) = delete;
    SimCode& operator=(const SimCode&) = delete;
};

// Used when the simulator calls back into firmware code (ISRs).
struct FirmwareCode {
    FirmwareCode() noexcept : saved_(std::exchange(sim_code_depth, 0)) {}
    ~FirmwareCode() { sim_code_depth = saved_; }
    FirmwareCode(const FirmwareCode&) = delete;
    FirmwareCode& operator=(const FirmwareCode&) = delete;

private:
    int saved_;
};

}  // namespace sim::detail
