#pragma once
// Minimal Arduino API on top of sim::Board, so that the original Arduino
// firmware cloned into legacy/ builds unchanged and runs in the simulator.
// Not an example to follow.

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include <concepts>
#include <cstdint>
#include <cstdio>
#include <type_traits>

#include "sim/board.hpp"

namespace legacy_hw {
sim::Board& board();
void set_board(sim::Board* board);
}  // namespace legacy_hw

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define RISING 3
#define NUM_DIGITAL_PINS 70
#define NOT_AN_INTERRUPT (-1)
#define A10 64
#define A11 65
#define A12 66

inline void pinMode(int pin, int mode) {
    legacy_hw::board().pin_mode(pin, mode == OUTPUT         ? sim::PinMode::Output
                                     : mode == INPUT_PULLUP ? sim::PinMode::InputPullup
                                                            : sim::PinMode::Input);
}
inline void digitalWrite(int pin, int value) {
    legacy_hw::board().digital_write(pin, value ? sim::Level::High : sim::Level::Low);
}
inline int digitalRead(int pin) { return legacy_hw::board().digital_read(pin) == sim::Level::High ? HIGH : LOW; }
inline void analogWrite(int pin, int duty) { legacy_hw::board().analog_write(pin, duty); }
inline int analogRead(int pin) { return legacy_hw::board().analog_read(pin); }
inline int digitalPinToInterrupt(int pin) {
    return (pin == 2 || pin == 3 || (pin >= 18 && pin <= 21)) ? pin : NOT_AN_INTERRUPT;
}
inline void attachInterrupt(int irq, void (*isr)(void), int /*mode: RISING only*/) {
    legacy_hw::board().attach_interrupt(irq, isr);
}
inline void noInterrupts() { legacy_hw::board().no_interrupts(); }
inline void interrupts() { legacy_hw::board().interrupts(); }
inline std::uint32_t micros() { return legacy_hw::board().micros(); }
inline std::uint32_t millis() { return legacy_hw::board().millis(); }

#define F(text) (text)

template <typename T>
T constrain(T x, T low, T high) {
    return x < low ? low : (x > high ? high : x);
}

struct SerialPort {
    void begin(long /*baud*/) {}
    int available() { return pending_ = legacy_hw::board().serial_read(), pending_ >= 0 ? 1 : 0; }
    int read() {
        const int c = pending_;
        pending_ = -1;
        return c;
    }
    void print(const char* text) { legacy_hw::board().serial_write(text); }
    void print(char c) {
        const char text[2] = {c, '\0'};
        print(text);
    }
    void print(double value, int digits = 2) {
        char buffer[32];
        std::snprintf(buffer, sizeof buffer, "%.*f", digits, value);
        print(buffer);
    }
    template <std::integral T>
    void print(T value) {
        char buffer[24];
        std::snprintf(buffer, sizeof buffer, "%lld", static_cast<long long>(value));
        print(buffer);
    }
    template <typename E>
        requires std::is_enum_v<E>
    void print(E value) {
        print(static_cast<long long>(value));
    }
    void println() { print("\n"); }
    void println(double value, int digits) {
        print(value, digits);
        println();
    }
    template <typename T>
    void println(T value) {
        print(value);
        println();
    }

private:
    int pending_ = -1;
};
extern SerialPort Serial;
