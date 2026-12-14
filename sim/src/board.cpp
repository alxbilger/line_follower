#include "sim/board.hpp"

#include <string>

#include "sim/alloc_scope.hpp"
#include "sim/simulator.hpp"

namespace sim {

namespace {
bool is_pwm_pin(int pin) { return (pin >= 2 && pin <= 13) || (pin >= 44 && pin <= 46); }
bool is_interrupt_pin(int pin) {
    return pin == 2 || pin == 3 || (pin >= 18 && pin <= 21);
}
bool is_analog_pin(int pin) { return pin >= kAnalogPinBase && pin < kPinCount; }

[[noreturn]] void fail(const char* function, int pin, const std::string& why) {
    throw HardwareError(std::string(function) + "(pin " + std::to_string(pin) + "): " + why);
}
}  // namespace

Board::Board(Simulator& sim) : sim_(sim) {}

void Board::check_pin(int pin, const char* function) const {
    if (pin < 0 || pin >= kPinCount) fail(function, pin, "no such pin on this board");
}

void Board::pin_mode(int pin, PinMode mode) {
    detail::SimCode scope;
    check_pin(pin, "pin_mode");
    if (mode == PinMode::Unset) fail("pin_mode", pin, "PinMode::Unset is not a valid mode");
    pins_[pin].mode = mode;
}

void Board::digital_write(int pin, Level level) {
    detail::SimCode scope;
    check_pin(pin, "digital_write");
    Pin& p = pins_[pin];
    if (p.mode != PinMode::Output) fail("digital_write", pin, "pin is not configured as Output");
    p.latch = level;
    p.duty = (level == Level::High) ? kPwmMax : 0;
}

Level Board::digital_read(int pin) const {
    detail::SimCode scope;
    check_pin(pin, "digital_read");
    const Pin& p = pins_[pin];
    switch (p.mode) {
        case PinMode::Unset: fail("digital_read", pin, "pin_mode() was never called for this pin");
        case PinMode::Output: return p.latch;
        default: return sim_.sample_digital(pin, p.mode);
    }
}

void Board::analog_write(int pin, int duty) {
    detail::SimCode scope;
    check_pin(pin, "analog_write");
    Pin& p = pins_[pin];
    if (!is_pwm_pin(pin)) fail("analog_write", pin, "this pin cannot generate PWM");
    if (p.mode != PinMode::Output) fail("analog_write", pin, "pin is not configured as Output");
    if (duty < 0 || duty > kPwmMax) {
        fail("analog_write", pin, "duty " + std::to_string(duty) + " outside [0, 255]");
    }
    p.duty = duty;
    p.latch = duty > 0 ? Level::High : Level::Low;
}

int Board::analog_read(int pin) const {
    detail::SimCode scope;
    check_pin(pin, "analog_read");
    if (!is_analog_pin(pin)) fail("analog_read", pin, "not an analog input (use pins 54..69)");
    const Pin& p = pins_[pin];
    if (p.mode == PinMode::Unset) fail("analog_read", pin, "pin_mode() was never called for this pin");
    if (p.mode == PinMode::Output) fail("analog_read", pin, "pin is configured as Output");
    return sim_.sample_analog(pin);
}

void Board::attach_interrupt(int pin, std::function<void()> isr) {
    detail::SimCode scope;
    check_pin(pin, "attach_interrupt");
    if (!is_interrupt_pin(pin)) fail("attach_interrupt", pin, "no interrupt on this pin (use 2, 3, 18..21)");
    const PinMode mode = pins_[pin].mode;
    if (mode != PinMode::Input && mode != PinMode::InputPullup) {
        fail("attach_interrupt", pin, "pin must be configured as an input first");
    }
    if (!isr) fail("attach_interrupt", pin, "empty ISR");
    interrupts_[pin].isr = std::move(isr);
    interrupts_[pin].pending = false;
}

void Board::detach_interrupt(int pin) {
    detail::SimCode scope;
    check_pin(pin, "detach_interrupt");
    interrupts_[pin].isr = nullptr;
    interrupts_[pin].pending = false;
}

void Board::no_interrupts() { irq_enabled_ = false; }

void Board::interrupts() {
    detail::SimCode scope;
    irq_enabled_ = true;
    fire_pending();
}

bool Board::interrupts_enabled() const noexcept { return irq_enabled_; }

std::uint32_t Board::micros() const noexcept {
    return static_cast<std::uint32_t>(origin_us_ + time_us_);
}

std::uint32_t Board::millis() const noexcept {
    return static_cast<std::uint32_t>((origin_us_ + time_us_) / 1000);
}

int Board::serial_read() {
    detail::SimCode scope;
    if (rx_.empty()) return -1;
    const char c = rx_.front();
    rx_.pop_front();
    return static_cast<unsigned char>(c);
}

void Board::serial_write(std::string_view text) {
    detail::SimCode scope;
    for (const char c : text) {
        if (c == '\n') {
            tx_lines_.push_back({time_us_, std::move(tx_partial_)});
            tx_partial_.clear();
        } else if (c != '\r') {
            tx_partial_.push_back(c);
        }
    }
}

void Board::raise_edge(int pin) {
    Interrupt& irq = interrupts_[pin];
    if (!irq.isr) return;
    if (!irq_enabled_ || in_isr_) {
        irq.pending = true;  // only one edge remembered
        return;
    }
    in_isr_ = true;
    irq_enabled_ = false;
    {
        detail::FirmwareCode firmware;
        irq.isr();
    }
    irq_enabled_ = true;
    in_isr_ = false;
}

void Board::fire_pending() {
    for (int pin = 0; pin < kPinCount; ++pin) {
        if (interrupts_[pin].pending && irq_enabled_ && !in_isr_) {
            interrupts_[pin].pending = false;
            raise_edge(pin);
        }
    }
}

}  // namespace sim
