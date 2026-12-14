#pragma once
// The physical world: a two-wheeled robot on a floor with a black line.
//
// Used by the test harness and the `run_*` tools. Firmware code must only
// use sim::Board, never the Simulator.

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "sim/board.hpp"
#include "sim/track.hpp"

namespace sim {

// Which line-sensor board is mounted (see SPEC.md).
enum class SensorBoard { RevA_TwoDigital, RevB_ThreeAnalog };

struct SimConfig {
    Track track = Track::oval();
    // Initial pose; defaults to the start pose of the track.
    std::optional<Pose> start_pose;
    SensorBoard sensor_board = SensorBoard::RevA_TwoDigital;
    // micros() wraps 2 s after power-on by default.
    std::uint64_t clock_origin_us = (std::uint64_t{1} << 32) - 2'000'000;
    bool driver_fault = false;
};

enum class Side { Left, Right };
enum class DriveMode { Coast, Brake, Forward, Reverse };

struct MotorObservation {
    DriveMode mode;
    double voltage;        // signed voltage actually applied to the motor, V
    double shaft_speed;    // rad/s, motor frame (positive with positive voltage)
};

class Simulator {
public:
    // Duration of one slice: the firmware loop() is called once per slice.
    static constexpr std::uint32_t kSliceUs = 100;

    explicit Simulator(SimConfig config);
    ~Simulator();
    Simulator(const Simulator&) = delete;
    Simulator& operator=(const Simulator&) = delete;

    [[nodiscard]] Board& board() noexcept;

    // Advances physics by `us` microseconds, firing interrupts as needed.
    void advance(std::uint32_t us);
    // To call after each firmware loop(): checks the board was left in a
    // sane state (interrupts enabled).
    void after_loop();

    // ---- Scenario controls ---------------------------------------------
    void send(std::string_view bytes);  // bytes received by the robot
    void teleport(Pose pose);           // pick the robot up and put it down
    void set_driver_fault(bool active);

    // ---- Observations ----------------------------------------------------
    [[nodiscard]] double time_s() const noexcept;  // since power-on
    [[nodiscard]] std::uint64_t time_us() const noexcept;
    [[nodiscard]] Pose pose() const noexcept;
    [[nodiscard]] double linear_speed() const noexcept;  // m/s, forward
    [[nodiscard]] MotorObservation motor(Side side) const;
    [[nodiscard]] bool motors_off() const;  // both coasting or braking
    // Distance between the middle of the sensor bar and the line.
    [[nodiscard]] double sensor_distance_to_line() const;
    [[nodiscard]] const Track& track() const noexcept;
    [[nodiscard]] int attached_interrupts() const;
    // Serial lines written since the last call.
    [[nodiscard]] std::vector<SerialLine> take_serial_lines();

    // Robot geometry, exposed for the SVG writer.
    static constexpr double kSensorForward = 0.07;  // m ahead of the axle
    static constexpr double kWheelBase = 0.12;      // m
    static constexpr double kWheelRadius = 0.03;    // m
    static constexpr int kTicksPerRev = 360;

private:
    friend class Board;
    struct Impl;
    [[nodiscard]] Level sample_digital(int pin, PinMode mode) const;
    [[nodiscard]] int sample_analog(int pin) const;

    std::unique_ptr<Impl> impl_;
};

// Writes an SVG picture of the track and of a trajectory.
void write_svg(const std::string& path, const Track& track, const std::vector<Vec2>& trajectory,
               const std::vector<std::string>& trajectory_colors);

}  // namespace sim
