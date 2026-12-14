// Runs one scenario with a firmware and writes what happened.
//
//   run_student [options]
//     --track oval|straight|short|wavy  track to follow (default: oval)
//     --rev-b                       mount the rev B (3 analog sensors) board
//     --time <s>                    simulated duration (default: 30)
//     --at <s> <bytes>              send <bytes> on the serial port at time <s>
//                                   (default: --at 0.5 g)
//     --fault <s> on|off            driver fault at time <s>
//     --csv <file>                  telemetry as CSV (default: run.csv)
//     --svg <file>                  picture of the run (default: run.svg)
//
// Example: run_student --track wavy --time 40 --at 0.5 g --at 20 s

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "testkit/alloc_tracker.hpp"
#include "testkit/harness.hpp"

namespace {

struct Action {
    double time_s;
    std::string bytes;     // serial bytes to send, or...
    int fault = -1;        // ...0/1 to clear/raise the driver fault
};

[[noreturn]] void usage(const char* message) {
    std::fprintf(stderr, "error: %s\nsee the comment at the top of tools/run.cpp\n", message);
    std::exit(2);
}

}  // namespace

int main(int argc, char** argv) {
    sim::SimConfig config;
    double duration = 30.0;
    std::vector<Action> actions;
    std::string csv_path = "run.csv";
    std::string svg_path = "run.svg";

    std::vector<std::string_view> args(argv + 1, argv + argc);
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string_view a = args[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= args.size()) usage("missing value");
            return std::string(args[++i]);
        };
        if (a == "--track") {
            const std::string name = next();
            if (name == "oval") config.track = sim::Track::oval();
            else if (name == "straight") config.track = sim::Track::straight(3.0);
            else if (name == "short") config.track = sim::Track::straight(0.6);
            else if (name == "wavy") config.track = sim::Track::wavy();
            else usage("unknown track");
        } else if (a == "--rev-b") {
            config.sensor_board = sim::SensorBoard::RevB_ThreeAnalog;
        } else if (a == "--time") {
            duration = std::atof(next().c_str());
        } else if (a == "--at") {
            const double t = std::atof(next().c_str());
            actions.push_back({t, next()});
        } else if (a == "--fault") {
            const double t = std::atof(next().c_str());
            actions.push_back({t, "", next() == "on" ? 1 : 0});
        } else if (a == "--csv") {
            csv_path = next();
        } else if (a == "--svg") {
            svg_path = next();
        } else {
            usage("unknown option");
        }
    }
    if (actions.empty()) actions.push_back({0.5, "g"});

    try {
        testkit::Harness h(std::move(config));
        double now = 0.0;
        std::stable_sort(actions.begin(), actions.end(),
                         [](const Action& x, const Action& y) { return x.time_s < y.time_s; });
        for (const Action& action : actions) {
            if (action.time_s > now) h.run_for(action.time_s - now);
            now = std::max(now, action.time_s);
            if (action.fault >= 0) h.sim().set_driver_fault(action.fault == 1);
            else h.send(action.bytes);
        }
        if (duration > now) h.run_for(duration - now);

        std::ofstream csv(csv_path);
        csv << "time_s,ms,state,u_left_V,u_right_V,v_left_ticks_s,v_right_ticks_s\n";
        for (const auto& t : h.telemetry()) {
            csv << t.time_s << ',' << t.ms << ',' << t.state << ',' << t.u_left << ',' << t.u_right << ','
                << t.v_left << ',' << t.v_right << '\n';
        }

        static const std::map<std::string, std::string> colors{
            {"FOLLOW", "#2a9d4a"}, {"LOST", "#e08a00"}, {"STOPPED", "#3366cc"}, {"FAULT", "#d33"}};
        std::vector<std::string> trajectory_colors;
        for (const auto& s : h.trajectory_states()) {
            const auto it = colors.find(s);
            trajectory_colors.push_back(it == colors.end() ? "#999" : it->second);
        }
        sim::write_svg(svg_path, h.sim().track(), h.trajectory(), trajectory_colors);

        std::printf("simulated %.1f s on '%s'\n", h.sim().time_s(), h.sim().track().name().c_str());
        std::printf("final state      : %s\n", h.state().value_or("(no telemetry)").c_str());
        std::printf("progress on line : %.2f m\n", h.progress_m());
        std::printf("telemetry lines  : %zu (malformed: %zu)\n", h.telemetry().size(), h.malformed_lines().size());
        std::printf("heap allocations : %zu after startup\n", h.firmware_allocations());
        for (const auto& line : h.info_lines()) std::printf("  %s\n", line.c_str());
        const auto& malformed = h.malformed_lines();
        for (std::size_t i = 0; i < malformed.size() && i < 5; ++i)
            std::printf("  not in the SPEC format: '%s'\n", malformed[i].c_str());
        if (malformed.size() > 5) std::printf("  ... and %zu more\n", malformed.size() - 5);
        std::printf("wrote %s and %s\n", csv_path.c_str(), svg_path.c_str());
    } catch (const std::exception& e) {
        std::fprintf(stderr, "firmware crashed: %s\n", e.what());
        return 1;
    }
    return 0;
}
