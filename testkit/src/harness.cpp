#include "testkit/harness.hpp"

#include <array>
#include <cstdlib>
#include <cmath>
#include <string_view>

#include "testkit/alloc_tracker.hpp"

namespace testkit {

namespace {
constexpr std::uint64_t kSamplePeriodUs = 10'000;

std::optional<double> to_number(std::string_view text) {
    // strtod rather than from_chars<double>: still missing in some
    // standard libraries students use.
    if (text.empty() || text.front() == ' ') return std::nullopt;
    const std::string copy(text);
    char* end = nullptr;
    const double value = std::strtod(copy.c_str(), &end);
    if (end != copy.c_str() + copy.size()) return std::nullopt;
    return value;
}
}  // namespace

std::optional<Telemetry> parse_telemetry(const std::string& line, double time_s) {
    std::array<std::string_view, 7> fields;
    std::string_view rest = line;
    for (std::size_t i = 0; i < fields.size(); ++i) {
        const auto comma = rest.find(',');
        if ((comma == std::string_view::npos) != (i + 1 == fields.size())) return std::nullopt;
        fields[i] = rest.substr(0, comma);
        if (comma != std::string_view::npos) rest.remove_prefix(comma + 1);
    }
    if (fields[0] != "T") return std::nullopt;
    Telemetry t{};
    t.time_s = time_s;
    const auto ms = to_number(fields[1]);
    if (!ms || *ms < 0 || std::floor(*ms) != *ms) return std::nullopt;
    t.ms = static_cast<std::uint32_t>(*ms);
    static constexpr std::array<std::string_view, 6> kStates{"INIT", "IDLE", "FOLLOW", "LOST", "STOPPED", "FAULT"};
    bool known = false;
    for (auto s : kStates) known = known || s == fields[2];
    if (!known) return std::nullopt;
    t.state = std::string(fields[2]);
    double* numbers[] = {&t.u_left, &t.u_right, &t.v_left, &t.v_right};
    for (std::size_t i = 0; i < 4; ++i) {
        const auto v = to_number(fields[3 + i]);
        if (!v || !std::isfinite(*v)) return std::nullopt;
        *numbers[i] = *v;
    }
    return t;
}

Harness::Harness(sim::SimConfig config) : sim_(std::make_unique<sim::Simulator>(std::move(config))) {
    firmware_ = fw::make_firmware(sim_->board());
    sim_->after_loop();
    alloc::reset_firmware_allocations();
    last_abscissa_ = sim_->track().abscissa(sim_->pose().position);
    collect_output();
}

Harness::~Harness() = default;

void Harness::destroy_firmware() {
    firmware_.reset();
    collect_output();
}

std::size_t Harness::firmware_allocations() const noexcept { return alloc::firmware_allocations(); }

std::optional<std::string> Harness::state() const {
    if (telemetry_.empty()) return std::nullopt;
    return telemetry_.back().state;
}

void Harness::step() {
    sim_->advance(sim::Simulator::kSliceUs);
    if (firmware_) {
        {
            alloc::FirmwareWindow window;
            firmware_->loop();
        }
        sim_->after_loop();
    }
    if (sim_->time_us() >= next_sample_us_) {
        sample();
        collect_output();
        next_sample_us_ += kSamplePeriodUs;
    }
}

void Harness::sample() {
    const sim::Vec2 position = sim_->pose().position;
    const sim::Track& track = sim_->track();
    const double s = track.abscissa(position);
    double ds = s - last_abscissa_;
    if (track.closed()) {
        if (ds > track.length() / 2) ds -= track.length();
        if (ds < -track.length() / 2) ds += track.length();
    }
    progress_ += ds;
    last_abscissa_ = s;
    trajectory_.push_back(position);
    trajectory_states_.push_back(telemetry_.empty() ? "" : telemetry_.back().state);
}

void Harness::collect_output() {
    for (auto& line : sim_->take_serial_lines()) {
        const double t = static_cast<double>(line.time_us) * 1e-6;
        if (!line.text.empty() && line.text.front() == '#') {
            info_.push_back(std::move(line.text));
        } else if (auto parsed = parse_telemetry(line.text, t)) {
            telemetry_.push_back(std::move(*parsed));
        } else {
            malformed_.push_back(std::move(line.text));
        }
    }
}

void Harness::run_for(double seconds) {
    const auto end = sim_->time_us() + static_cast<std::uint64_t>(std::llround(seconds * 1e6));
    while (sim_->time_us() < end) step();
    collect_output();
}

bool Harness::run_until(const std::function<bool()>& condition, double timeout_s) {
    const auto end = sim_->time_us() + static_cast<std::uint64_t>(std::llround(timeout_s * 1e6));
    while (sim_->time_us() < end) {
        step();
        collect_output();
        if (condition()) return true;
    }
    return condition();
}

bool Harness::run_until_state(const std::string& state, double timeout_s) {
    return run_until([&] { return this->state() == state; }, timeout_s);
}

}  // namespace testkit
