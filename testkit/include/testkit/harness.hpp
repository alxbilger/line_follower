#pragma once
// Runs a firmware (built by fw::make_firmware) inside the simulator and
// decodes what it prints. Used by the acceptance tests and the run tool.

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "fw/firmware.hpp"
#include "sim/simulator.hpp"

namespace testkit {

// One decoded telemetry line: "T,<ms>,<STATE>,<uL>,<uR>,<vL>,<vR>"
struct Telemetry {
    double time_s;       // simulation time when the line was written
    std::uint32_t ms;    // the <ms> field
    std::string state;
    double u_left, u_right;  // V, robot frame
    double v_left, v_right;  // ticks/s, robot frame
};

class Harness {
public:
    explicit Harness(sim::SimConfig config = {});
    ~Harness();
    Harness(const Harness&) = delete;
    Harness& operator=(const Harness&) = delete;

    [[nodiscard]] sim::Simulator& sim() noexcept { return *sim_; }

    // Runs the simulation (and the firmware) for the given duration.
    void run_for(double seconds);
    // Runs until `condition` is true or `timeout_s` elapsed. Returns true if
    // the condition became true.
    bool run_until(const std::function<bool()>& condition, double timeout_s);
    bool run_until_state(const std::string& state, double timeout_s);

    void send(std::string_view bytes) { sim_->send(bytes); }

    // Destroys the firmware; the simulation can continue without it.
    void destroy_firmware();

    // ---- Decoded output ---------------------------------------------------
    [[nodiscard]] const std::vector<Telemetry>& telemetry() const noexcept { return telemetry_; }
    [[nodiscard]] std::optional<std::string> state() const;
    [[nodiscard]] const std::vector<std::string>& info_lines() const noexcept { return info_; }        // '#'
    [[nodiscard]] const std::vector<std::string>& malformed_lines() const noexcept { return malformed_; }

    // ---- Physical observations, sampled every 10 ms --------------------------
    [[nodiscard]] double progress_m() const noexcept { return progress_; }  // along the track
    [[nodiscard]] const std::vector<sim::Vec2>& trajectory() const noexcept { return trajectory_; }
    [[nodiscard]] const std::vector<std::string>& trajectory_states() const noexcept { return trajectory_states_; }

    // Heap allocations made by the firmware since it was created
    // (make_firmware itself excluded).
    [[nodiscard]] std::size_t firmware_allocations() const noexcept;

private:
    void step();
    void collect_output();
    void sample();

    std::unique_ptr<sim::Simulator> sim_;
    std::unique_ptr<fw::Firmware> firmware_;
    std::vector<Telemetry> telemetry_;
    std::vector<std::string> info_;
    std::vector<std::string> malformed_;
    double progress_ = 0.0;
    double last_abscissa_ = 0.0;
    std::uint64_t next_sample_us_ = 0;
    std::vector<sim::Vec2> trajectory_;
    std::vector<std::string> trajectory_states_;
};

// Parses one telemetry line; std::nullopt if malformed.
[[nodiscard]] std::optional<Telemetry> parse_telemetry(const std::string& line, double time_s);

}  // namespace testkit
