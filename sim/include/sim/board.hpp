#pragma once
// Simulated microcontroller board ("the hardware").
//
// This is the ONLY hardware your firmware can talk to. It mimics an
// Arduino Mega: numbered pins, PWM outputs, pin-change interrupts, a
// microsecond clock and a serial port.
//
// Misusing the hardware (reading a pin that was never configured, PWM on
// a pin that cannot do PWM, ...) throws sim::HardwareError: on a real
// board you would get silent garbage instead.
//
// You must NOT modify the simulator.

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace sim {

enum class Level : std::uint8_t { Low = 0, High = 1 };
enum class PinMode : std::uint8_t { Unset, Input, InputPullup, Output };

class HardwareError : public std::logic_error {
public:
    using std::logic_error::logic_error;
};

inline constexpr int kPinCount = 70;
inline constexpr int kAnalogPinBase = 54;  // A0 == pin 54, A10 == pin 64...
inline constexpr int kPwmMax = 255;
inline constexpr int kAdcMax = 1023;

// One complete line written on the serial port, with the (64-bit,
// never wrapping) simulation time at which its '\n' was written.
struct SerialLine {
    std::uint64_t time_us;
    std::string text;
};

class Simulator;

class Board {
public:
    Board(const Board&) = delete;
    Board& operator=(const Board&) = delete;
    Board(Board&&) = delete;
    Board& operator=(Board&&) = delete;
    ~Board() = default;

    // ---- GPIO -----------------------------------------------------------
    void pin_mode(int pin, PinMode mode);
    void digital_write(int pin, Level level);
    [[nodiscard]] Level digital_read(int pin) const;

    // PWM output, duty in [0, 255]. Pin must be Output and PWM capable
    // (pins 2..13 and 44..46).
    void analog_write(int pin, int duty);

    // ADC input, result in [0, 1023]. Pin must be an analog pin (54..69)
    // configured as Input.
    [[nodiscard]] int analog_read(int pin) const;

    // ---- Interrupts -----------------------------------------------------
    // Calls `isr` on every rising edge of `pin`. Only pins 2, 3, 18, 19,
    // 20 and 21 support interrupts; the pin must be an input.
    // The ISR runs "asynchronously": at any time between two calls your
    // firmware makes to the board, never in the middle of your own code
    // unless interrupts are enabled. While an ISR runs, interrupts are
    // disabled.
    void attach_interrupt(int pin, std::function<void()> isr);
    void detach_interrupt(int pin);

    // Global interrupt mask (like cli()/sei()). While disabled, at most ONE
    // edge per pin is remembered and delivered when interrupts are
    // re-enabled; further edges are lost.
    void no_interrupts();
    void interrupts();
    [[nodiscard]] bool interrupts_enabled() const noexcept;

    // ---- Time -----------------------------------------------------------
    // Microseconds since an arbitrary origin. 32-bit: it WRAPS AROUND.
    [[nodiscard]] std::uint32_t micros() const noexcept;
    [[nodiscard]] std::uint32_t millis() const noexcept;

    // ---- Serial ---------------------------------------------------------
    // Returns the next received byte, or -1 if none is available.
    [[nodiscard]] int serial_read();
    void serial_write(std::string_view text);

private:
    friend class Simulator;
    explicit Board(Simulator& sim);

    struct Pin {
        PinMode mode = PinMode::Unset;
        Level latch = Level::Low;
        int duty = 0;
    };
    struct Interrupt {
        std::function<void()> isr;
        bool pending = false;
    };

    void check_pin(int pin, const char* function) const;
    void raise_edge(int pin);  // called by the simulator
    void fire_pending();

    Simulator& sim_;
    std::array<Pin, kPinCount> pins_{};
    std::array<Interrupt, kPinCount> interrupts_{};
    bool irq_enabled_ = true;
    bool in_isr_ = false;
    std::uint64_t time_us_ = 0;    // since power-on
    std::uint64_t origin_us_ = 0;  // value of the clock at power-on
    std::deque<char> rx_;
    std::string tx_partial_;
    std::vector<SerialLine> tx_lines_;
};

}  // namespace sim
