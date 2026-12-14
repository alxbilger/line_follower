#include "sim/simulator.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "sim/alloc_scope.hpp"

namespace sim {

namespace {
// ---- Wiring (documented in SPEC.md) ----------------------------------------
struct MotorWiring {
    int in1, in2, pwm;
    bool mirrored;  // mounted the other way round: positive voltage drives the wheel backwards
    int enc_a, enc_b;
};
constexpr MotorWiring kWiring[2] = {
    {34, 35, 12, true, 18, 31},   // left
    {37, 36, 8, false, 19, 38},   // right
};
constexpr int kLineLeftPin = 64;    // A10
constexpr int kLineMiddlePin = 65;  // A11 (rev A: right sensor, rev B: centre sensor)
constexpr int kLineRightPin = 66;   // A12 (rev B only)
constexpr int kDriverFaultPin = 40;  // Low = fault
constexpr int kBoardRevPin = 41;     // Low = rev B sensor board

// ---- Physics ------------------------------------------------------------------
constexpr double kSupplyV = 12.0;
constexpr double kMotorGain = 1.5;    // rad/s per volt (steady state)
constexpr double kMotorTau = 0.10;    // s
constexpr double kCoastTau = 0.35;    // s
constexpr double kBrakeTau = 0.03;    // s
constexpr double kStiction = 0.4;     // V lost to friction
constexpr double kTwoPi = 6.283185307179586;
constexpr double kTickAngle = kTwoPi / Simulator::kTicksPerRev;

constexpr double kDigitalSensorLateral = 0.008;  // rev A: +/- 8 mm
constexpr double kAnalogSensorLateral = 0.012;   // rev B: +/- 12 mm
constexpr double kAnalogSpot = 0.004;            // optical spot radius

struct MotorState {
    double omega = 0.0;  // rad/s, motor frame
    double angle = 0.0;  // rad, motor frame
};
}  // namespace

struct Simulator::Impl {
    explicit Impl(SimConfig cfg, Simulator& owner)
        : config(std::move(cfg)), board(owner), pose(config.start_pose.value_or(config.track.start())),
          driver_fault(config.driver_fault) {
        board.origin_us_ = config.clock_origin_us;
    }

    SimConfig config;
    Board board;
    Pose pose;
    bool driver_fault;
    MotorState motors[2];
    Level enc_b[2] = {Level::Low, Level::Low};
    double linear_speed = 0.0;

    [[nodiscard]] Level output_level(int pin) const {
        const auto& p = board.pins_[pin];
        return p.mode == PinMode::Output ? p.latch : Level::Low;  // driver has pull-downs
    }
    [[nodiscard]] int output_duty(int pin) const {
        const auto& p = board.pins_[pin];
        return p.mode == PinMode::Output ? p.duty : 0;
    }

    [[nodiscard]] MotorObservation observe(int i) const {
        const MotorWiring& w = kWiring[i];
        const Level a = output_level(w.in1);
        const Level b = output_level(w.in2);
        const double magnitude = kSupplyV * output_duty(w.pwm) / kPwmMax;
        DriveMode mode = DriveMode::Coast;
        double v = 0.0;
        if (driver_fault) {
            mode = DriveMode::Coast;  // the driver disables its outputs
        } else if (a == Level::High && b == Level::High) {
            mode = DriveMode::Brake;
        } else if (a == Level::High && magnitude > 0) {
            mode = DriveMode::Forward;
            v = magnitude;
        } else if (b == Level::High && magnitude > 0) {
            mode = DriveMode::Reverse;
            v = -magnitude;
        }
        return {mode, v, motors[i].omega};
    }

    void step_motor(int i, double dt) {
        const MotorObservation obs = observe(i);
        MotorState& m = motors[i];
        switch (obs.mode) {
            case DriveMode::Forward:
            case DriveMode::Reverse: {
                const double effective = std::copysign(std::max(0.0, std::abs(obs.voltage) - kStiction), obs.voltage);
                m.omega += dt * (kMotorGain * effective - m.omega) / kMotorTau;
                break;
            }
            case DriveMode::Coast: m.omega -= dt * m.omega / kCoastTau; break;
            case DriveMode::Brake: m.omega -= dt * m.omega / kBrakeTau; break;
        }
        const double before = m.angle;
        m.angle += m.omega * dt;
        // Rising edges of channel A: one per tick boundary crossed.
        const auto first = static_cast<long long>(std::floor(before / kTickAngle));
        const auto last = static_cast<long long>(std::floor(m.angle / kTickAngle));
        const long long edges = last > first ? last - first : first - last;
        if (edges > 0) {
            enc_b[i] = m.omega >= 0 ? Level::High : Level::Low;
            for (long long e = 0; e < edges; ++e) board.raise_edge(kWiring[i].enc_a);
        }
    }

    void step(double dt) {
        step_motor(0, dt);
        step_motor(1, dt);
        const double wheel_left = (kWiring[0].mirrored ? -1.0 : 1.0) * motors[0].omega;
        const double wheel_right = (kWiring[1].mirrored ? -1.0 : 1.0) * motors[1].omega;
        const double v_left = wheel_left * kWheelRadius;
        const double v_right = wheel_right * kWheelRadius;
        linear_speed = 0.5 * (v_left + v_right);
        const double omega = (v_right - v_left) / kWheelBase;
        const double mid_heading = pose.heading + 0.5 * omega * dt;
        pose.position.x += linear_speed * std::cos(mid_heading) * dt;
        pose.position.y += linear_speed * std::sin(mid_heading) * dt;
        pose.heading += omega * dt;
    }

    [[nodiscard]] double sensor_distance(double lateral) const {
        return config.track.distance(pose.to_world({kSensorForward, lateral}));
    }

    [[nodiscard]] int analog_sensor(double lateral) const {
        const double half = config.track.width() / 2;
        const double coverage = std::clamp((half + kAnalogSpot - sensor_distance(lateral)) / (2 * kAnalogSpot), 0.0, 1.0);
        return static_cast<int>(std::lround(80 + 840 * coverage));
    }

    // Returns -1 when nothing drives the pin.
    [[nodiscard]] int driven_level(int pin) const {
        const bool rev_b = config.sensor_board == SensorBoard::RevB_ThreeAnalog;
        const double half = config.track.width() / 2;
        for (int i = 0; i < 2; ++i) {
            if (pin == kWiring[i].enc_b) return static_cast<int>(enc_b[i]);
            if (pin == kWiring[i].enc_a) {
                const double phase = motors[i].angle / kTickAngle - std::floor(motors[i].angle / kTickAngle);
                return phase < 0.5 ? 1 : 0;
            }
        }
        if (pin == kDriverFaultPin) return driver_fault ? 0 : 1;
        if (pin == kBoardRevPin) return rev_b ? 0 : -1;
        if (!rev_b) {
            if (pin == kLineLeftPin) return sensor_distance(+kDigitalSensorLateral) < half ? 0 : 1;
            if (pin == kLineMiddlePin) return sensor_distance(-kDigitalSensorLateral) < half ? 0 : 1;
        } else {
            if (pin == kLineLeftPin || pin == kLineMiddlePin || pin == kLineRightPin) {
                return analog_value(pin) >= 512 ? 1 : 0;
            }
        }
        return -1;
    }

    [[nodiscard]] int analog_value(int pin) const {
        const bool rev_b = config.sensor_board == SensorBoard::RevB_ThreeAnalog;
        if (rev_b) {
            if (pin == kLineLeftPin) return analog_sensor(+kAnalogSensorLateral);
            if (pin == kLineMiddlePin) return analog_sensor(0.0);
            if (pin == kLineRightPin) return analog_sensor(-kAnalogSensorLateral);
        }
        const int level = driven_level(pin);
        return level == 1 ? kAdcMax : 0;
    }
};

Simulator::Simulator(SimConfig config) : impl_(std::make_unique<Impl>(std::move(config), *this)) {}
Simulator::~Simulator() = default;

Board& Simulator::board() noexcept { return impl_->board; }

void Simulator::advance(std::uint32_t us) {
    detail::SimCode scope;
    while (us > 0) {
        const std::uint32_t slice = std::min(us, kSliceUs);
        impl_->step(slice * 1e-6);
        impl_->board.time_us_ += slice;
        us -= slice;
    }
}

void Simulator::after_loop() {
    if (!impl_->board.irq_enabled_) {
        throw HardwareError("loop() returned with interrupts disabled");
    }
}

void Simulator::send(std::string_view bytes) {
    detail::SimCode scope;
    for (const char c : bytes) impl_->board.rx_.push_back(c);
}

void Simulator::teleport(Pose pose) { impl_->pose = pose; }
void Simulator::set_driver_fault(bool active) { impl_->driver_fault = active; }

double Simulator::time_s() const noexcept { return static_cast<double>(impl_->board.time_us_) * 1e-6; }
std::uint64_t Simulator::time_us() const noexcept { return impl_->board.time_us_; }
Pose Simulator::pose() const noexcept { return impl_->pose; }
double Simulator::linear_speed() const noexcept { return impl_->linear_speed; }

MotorObservation Simulator::motor(Side side) const {
    return impl_->observe(side == Side::Left ? 0 : 1);
}

bool Simulator::motors_off() const {
    return motor(Side::Left).voltage == 0.0 && motor(Side::Right).voltage == 0.0;
}

double Simulator::sensor_distance_to_line() const { return impl_->sensor_distance(0.0); }
const Track& Simulator::track() const noexcept { return impl_->config.track; }

int Simulator::attached_interrupts() const {
    return static_cast<int>(std::count_if(impl_->board.interrupts_.begin(), impl_->board.interrupts_.end(),
                                          [](const auto& irq) { return static_cast<bool>(irq.isr); }));
}

std::vector<SerialLine> Simulator::take_serial_lines() {
    detail::SimCode scope;
    return std::exchange(impl_->board.tx_lines_, {});
}

Level Simulator::sample_digital(int pin, PinMode mode) const {
    const int level = impl_->driven_level(pin);
    if (level < 0) return mode == PinMode::InputPullup ? Level::High : Level::Low;  // floating
    return level == 1 ? Level::High : Level::Low;
}

int Simulator::sample_analog(int pin) const { return impl_->analog_value(pin); }

}  // namespace sim
