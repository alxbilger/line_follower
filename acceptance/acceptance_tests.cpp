// Acceptance tests: black-box checks of SPEC.md.
//
// They only look at what an observer could see on the real robot: what it
// prints on the serial port and what its wheels do. They do not look at your
// classes: test those with your own unit tests.

#include <algorithm>
#include <cmath>
#include <numeric>
#include <string>

#include "testkit/harness.hpp"
#include "testkit/test.hpp"

using testkit::Harness;

namespace {

sim::SimConfig on_oval() { return {}; }

sim::SimConfig on_straight(double length_m) {
    sim::SimConfig config;
    config.track = sim::Track::straight(length_m);
    return config;
}

sim::SimConfig off_line() {
    sim::SimConfig config;  // oval, robot in the middle of it: far from the line
    config.start_pose = sim::Pose{{0.0, 0.0}, 0.0};
    return config;
}

std::string state_of(const Harness& h) { return h.state().value_or("<no telemetry yet>"); }

// Boots, waits for IDLE, sends START and waits for FOLLOW.
void start_following(Harness& h) {
    REQUIRE_MSG(h.run_until_state("IDLE", 0.5), "never reached IDLE, state = " + state_of(h));
    h.send("g");
    REQUIRE_MSG(h.run_until_state("FOLLOW", 0.3), "START did not lead to FOLLOW, state = " + state_of(h));
}

bool ever_reported(const Harness& h, const std::string& state, double since_s = 0.0) {
    return std::any_of(h.telemetry().begin(), h.telemetry().end(),
                       [&](const testkit::Telemetry& t) { return t.time_s >= since_s && t.state == state; });
}

}  // namespace

// ---------------------------------------------------------------------------
TEST_CASE("boot: reaches IDLE quickly, motors off") {
    Harness h(on_oval());
    REQUIRE_MSG(h.run_until_state("IDLE", 0.5), "state = " + state_of(h));
    CHECK(h.sim().motors_off());
    h.run_for(1.0);
    CHECK_EQ(state_of(h), "IDLE");
    CHECK(h.sim().motors_off());
    CHECK(h.malformed_lines().empty());
}

TEST_CASE("telemetry: well formed, every 100 ms, across the micros() wrap-around") {
    Harness h(on_oval());
    h.run_for(5.0);  // the simulated micros() wraps 2 s after power-on
    for (const auto& line : h.malformed_lines()) CHECK_MSG(false, "malformed line: '" + line + "'");
    const auto& t = h.telemetry();
    CHECK(t.size() >= 49 && t.size() <= 51);
    for (std::size_t i = 1; i < t.size(); ++i) {
        const double period = t[i].time_s - t[i - 1].time_s;
        CHECK_MSG(period > 0.098 && period < 0.102,
                  "lines " + std::to_string(i - 1) + " and " + std::to_string(i) + " are " +
                      std::to_string(period * 1000) + " ms apart");
        const auto ms_step = static_cast<long>(t[i].ms) - static_cast<long>(t[i - 1].ms);
        CHECK_MSG(ms_step >= 98 && ms_step <= 102, "the <ms> field jumped by " + std::to_string(ms_step));
    }
}

TEST_CASE("start: ignored when no sensor sees the line") {
    Harness h(off_line());
    REQUIRE(h.run_until_state("IDLE", 0.5));
    h.send("g");
    h.run_for(2.0);
    CHECK_EQ(state_of(h), "IDLE");
    CHECK(h.sim().motors_off());
}

TEST_CASE("follow: laps the oval without losing the line") {
    Harness h(on_oval());
    start_following(h);
    const double since = h.sim().time_s();
    h.run_for(40.0);
    CHECK_MSG(h.progress_m() > 2.8, "progress along the line: " + std::to_string(h.progress_m()) + " m");
    CHECK_EQ(state_of(h), "FOLLOW");
    CHECK_MSG(!ever_reported(h, "LOST", since), "the robot lost the line");
    CHECK(h.sim().sensor_distance_to_line() < 0.02);
}

TEST_CASE("speed: both wheels regulated at 150 ticks/s on a straight line") {
    Harness h(on_straight(3.0));
    start_following(h);
    const double settle_end = h.sim().time_s() + 1.5;
    h.run_for(2.5);
    double sum_left = 0;
    double sum_right = 0;
    int n = 0;
    for (const auto& t : h.telemetry()) {
        if (t.time_s < settle_end) continue;
        sum_left += t.v_left;
        sum_right += t.v_right;
        ++n;
        CHECK_MSG(t.u_left > 0 && t.u_right > 0, "voltages must be positive when going forward (robot frame)");
    }
    REQUIRE(n >= 9);
    CHECK_NEAR(sum_left / n, 150.0, 15.0);
    CHECK_NEAR(sum_right / n, 150.0, 15.0);
}

TEST_CASE("stop: STOP halts the robot, only ACK leaves STOPPED") {
    Harness h(on_oval());
    start_following(h);
    h.run_for(2.0);
    h.send("s");
    CHECK_MSG(h.run_until([&] { return h.sim().motors_off(); }, 0.1), "motors still powered 100 ms after STOP");
    CHECK(h.run_until_state("STOPPED", 0.2));
    h.run_for(1.0);
    CHECK(std::abs(h.sim().linear_speed()) < 0.005);
    h.send("g");  // START is not a valid way out of STOPPED
    h.run_for(0.5);
    CHECK_EQ(state_of(h), "STOPPED");
    CHECK(h.sim().motors_off());
    h.send("a");
    CHECK_MSG(h.run_until_state("IDLE", 0.2), "ACK did not lead to IDLE, state = " + state_of(h));
    h.send("g");
    CHECK_MSG(h.run_until_state("FOLLOW", 0.2), "START after ACK did not lead to FOLLOW, state = " + state_of(h));
}

TEST_CASE("lost: losing the line stops the motors, finding it resumes") {
    Harness h(on_oval());
    start_following(h);
    h.run_for(2.0);
    h.sim().teleport(sim::Pose{{0.0, 0.0}, 0.0});  // pick the robot up, away from the line
    CHECK_MSG(h.run_until([&] { return h.sim().motors_off(); }, 0.1), "motors still powered without line");
    CHECK_MSG(h.run_until_state("LOST", 0.2), "state = " + state_of(h));
    h.run_for(1.0);
    CHECK_EQ(state_of(h), "LOST");
    CHECK(h.sim().motors_off());
    h.sim().teleport(h.sim().track().pose_at(0.4));  // put it back on the line
    CHECK_MSG(h.run_until_state("FOLLOW", 0.2), "state = " + state_of(h));
    h.run_for(2.0);
    CHECK_EQ(state_of(h), "FOLLOW");
    CHECK(!h.sim().motors_off());
}

TEST_CASE("lost: gives up after 5 s and stops") {
    Harness h(on_straight(0.6));  // the line ends after 60 cm
    start_following(h);
    REQUIRE_MSG(h.run_until_state("LOST", 15.0), "never reached LOST, state = " + state_of(h));
    const double lost_at = h.telemetry().back().time_s;
    REQUIRE_MSG(h.run_until_state("STOPPED", 6.0), "state = " + state_of(h));
    const double stopped_at = h.telemetry().back().time_s;
    CHECK_NEAR(stopped_at - lost_at, 5.0, 0.2);
    CHECK(h.sim().motors_off());
}

TEST_CASE("fault: a driver fault stops everything, ACK only once it is cleared") {
    Harness h(on_oval());
    start_following(h);
    h.run_for(2.0);
    h.sim().set_driver_fault(true);
    REQUIRE_MSG(h.run_until_state("FAULT", 0.2), "state = " + state_of(h));
    const auto fault_lines = std::count_if(h.info_lines().begin(), h.info_lines().end(),
                                           [](const std::string& l) { return l.rfind("#FAULT", 0) == 0; });
    CHECK_MSG(fault_lines == 1, "expected exactly one '#FAULT...' line, got " + std::to_string(fault_lines));
    h.send("a");  // fault still present: ACK must be ignored
    h.run_for(0.5);
    CHECK_EQ(state_of(h), "FAULT");
    h.sim().set_driver_fault(false);  // the driver works again...
    h.run_for(0.5);
    CHECK_EQ(state_of(h), "FAULT");  // ...but the robot waits for an ACK
    CHECK_MSG(h.sim().motors_off(), "motors powered in FAULT");
    h.send("a");
    CHECK_MSG(h.run_until_state("IDLE", 0.5), "state = " + state_of(h));
}

TEST_CASE("fault: powering on with a driver fault leads to FAULT") {
    sim::SimConfig config = on_oval();
    config.driver_fault = true;
    Harness h(std::move(config));
    REQUIRE_MSG(h.run_until_state("FAULT", 0.5), "state = " + state_of(h));
    h.send("g");
    h.run_for(0.5);
    CHECK_EQ(state_of(h), "FAULT");
    h.sim().set_driver_fault(false);
    h.send("a");
    CHECK_MSG(h.run_until_state("IDLE", 0.5), "state = " + state_of(h));
}

TEST_CASE("commands: unknown bytes and irrelevant commands are ignored") {
    Harness h(on_oval());
    REQUIRE(h.run_until_state("IDLE", 0.5));
    h.send("xyz\r\n?G S A");
    h.run_for(0.5);
    CHECK_EQ(state_of(h), "IDLE");
    h.send("s");  // STOP in IDLE: nothing to stop
    h.run_for(0.3);
    CHECK_EQ(state_of(h), "IDLE");
    h.send("a");  // ACK in IDLE: nothing to acknowledge
    h.run_for(0.3);
    CHECK_EQ(state_of(h), "IDLE");
    h.send("g");
    CHECK(h.run_until_state("FOLLOW", 0.2));
    h.send("g");  // START while following: keep following
    h.run_for(0.5);
    CHECK_EQ(state_of(h), "FOLLOW");
    CHECK(h.malformed_lines().empty());
}

TEST_CASE("real-time: no heap allocation after make_firmware()") {
    Harness h(on_oval());
    start_following(h);
    h.run_for(3.0);
    h.send("s");
    h.run_for(0.5);
    h.send("a");
    h.run_for(0.3);
    h.send("g");
    h.run_for(1.0);
    h.sim().teleport(sim::Pose{{0.0, 0.0}, 0.0});
    h.run_for(1.0);
    h.sim().set_driver_fault(true);
    h.run_for(0.5);
    h.sim().set_driver_fault(false);
    h.send("a");
    h.run_for(0.5);
    CHECK_MSG(h.firmware_allocations() == 0,
              std::to_string(h.firmware_allocations()) + " heap allocation(s) made by the firmware");
}

TEST_CASE("shutdown: destroying the firmware leaves the hardware safe") {
    Harness h(on_oval());
    start_following(h);
    h.run_for(1.0);
    h.destroy_firmware();
    CHECK_MSG(h.sim().attached_interrupts() == 0, "interrupt handlers still attached to a destroyed firmware");
    CHECK_MSG(h.sim().motors_off(), "motors still powered after shutdown");
    h.run_for(0.5);  // the wheels keep turning for a while: no ISR may run
}

// ---------------------------------------------------------------------------
// Rev B sensor board (SPEC.md §1.5, task 8).

namespace {
sim::SimConfig rev_b() {
    sim::SimConfig config;
    config.sensor_board = sim::SensorBoard::RevB_ThreeAnalog;
    return config;
}
}  // namespace

TEST_CASE("rev B: follows the oval") {
    Harness h(rev_b());
    start_following(h);
    const double since = h.sim().time_s();
    h.run_for(40.0);
    CHECK_MSG(h.progress_m() > 2.8, "progress along the line: " + std::to_string(h.progress_m()) + " m");
    CHECK_EQ(state_of(h), "FOLLOW");
    CHECK_MSG(!ever_reported(h, "LOST", since), "the robot lost the line");
}

TEST_CASE("rev B: START ignored away from the line") {
    sim::SimConfig config = rev_b();
    config.start_pose = sim::Pose{{0.0, 0.0}, 0.0};
    Harness h(std::move(config));
    REQUIRE(h.run_until_state("IDLE", 0.5));
    h.send("g");
    h.run_for(1.0);
    CHECK_EQ(state_of(h), "IDLE");
    CHECK(h.sim().motors_off());
}

TEST_CASE("rev B: losing and finding the line") {
    Harness h(rev_b());
    start_following(h);
    h.run_for(2.0);
    h.sim().teleport(sim::Pose{{0.0, 0.0}, 0.0});
    CHECK_MSG(h.run_until_state("LOST", 0.2), "state = " + state_of(h));
    h.sim().teleport(h.sim().track().pose_at(0.4));
    CHECK_MSG(h.run_until_state("FOLLOW", 0.2), "state = " + state_of(h));
}
