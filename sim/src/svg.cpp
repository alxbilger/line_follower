#include <algorithm>
#include <fstream>
#include <limits>
#include <stdexcept>

#include "sim/simulator.hpp"

namespace sim {

void write_svg(const std::string& path, const Track& track, const std::vector<Vec2>& trajectory,
               const std::vector<std::string>& trajectory_colors) {
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = min_x;
    double max_x = -min_x;
    double max_y = -min_x;
    auto grow = [&](Vec2 p) {
        min_x = std::min(min_x, p.x);
        min_y = std::min(min_y, p.y);
        max_x = std::max(max_x, p.x);
        max_y = std::max(max_y, p.y);
    };
    std::for_each(track.points().begin(), track.points().end(), grow);
    std::for_each(trajectory.begin(), trajectory.end(), grow);
    const double margin = 0.1;
    min_x -= margin;
    min_y -= margin;
    max_x += margin;
    max_y += margin;
    const double scale = 800.0 / std::max(max_x - min_x, max_y - min_y);
    auto px = [&](Vec2 p) {
        return std::to_string((p.x - min_x) * scale) + "," + std::to_string((max_y - p.y) * scale);
    };

    std::ofstream out(path);
    if (!out) throw std::runtime_error("cannot write " + path);
    out << "<svg xmlns='http://www.w3.org/2000/svg' width='" << (max_x - min_x) * scale << "' height='"
        << (max_y - min_y) * scale << "' style='background:#f4f1ea'>\n";
    out << "<polyline fill='none' stroke='#222' stroke-linejoin='round' stroke-width='" << track.width() * scale
        << "' points='";
    for (const Vec2& p : track.points()) out << px(p) << ' ';
    if (track.closed()) out << px(track.points().front());
    out << "'/>\n";
    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        const std::string& color = i < trajectory_colors.size() ? trajectory_colors[i] : std::string("#d33");
        out << "<line x1='" << (trajectory[i - 1].x - min_x) * scale << "' y1='" << (max_y - trajectory[i - 1].y) * scale
            << "' x2='" << (trajectory[i].x - min_x) * scale << "' y2='" << (max_y - trajectory[i].y) * scale
            << "' stroke='" << color << "' stroke-width='2'/>\n";
    }
    out << "</svg>\n";
}

}  // namespace sim
