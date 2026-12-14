#include "sim/track.hpp"

#include <algorithm>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace sim {

namespace {
constexpr double kLineWidth = 0.025;  // 25 mm black tape
constexpr double kStep = 0.01;        // polyline resolution

void append_arc(std::vector<Vec2>& pts, Vec2 centre, double radius, double from, double to) {
    const int n = static_cast<int>(std::ceil(std::abs(to - from) * radius / kStep));
    for (int i = 1; i <= n; ++i) {
        const double a = from + (to - from) * i / n;
        pts.push_back({centre.x + radius * std::cos(a), centre.y + radius * std::sin(a)});
    }
}

void append_segment(std::vector<Vec2>& pts, Vec2 to) {
    const Vec2 from = pts.back();
    const int n = std::max(1, static_cast<int>(std::ceil((to - from).norm() / kStep)));
    for (int i = 1; i <= n; ++i) {
        pts.push_back(from + (static_cast<double>(i) / n) * (to - from));
    }
}
}  // namespace

Track::Track(std::string name, std::vector<Vec2> points, bool closed, double width_m, Pose start)
    : name_(std::move(name)), points_(std::move(points)), closed_(closed), width_(width_m), start_(start) {
    if (points_.size() < 2) throw std::invalid_argument("Track needs at least 2 points");
    cumulative_.reserve(points_.size());
    cumulative_.push_back(0.0);
    for (std::size_t i = 1; i < points_.size(); ++i) {
        cumulative_.push_back(cumulative_.back() + (points_[i] - points_[i - 1]).norm());
    }
    length_ = cumulative_.back();
    if (closed_) length_ += (points_.front() - points_.back()).norm();
}

Track Track::oval() {
    constexpr double half = 0.3;
    constexpr double r = 0.25;
    constexpr double pi = std::numbers::pi;
    std::vector<Vec2> pts{{-half, -r}};
    append_segment(pts, {half, -r});
    append_arc(pts, {half, 0.0}, r, -pi / 2, pi / 2);
    append_segment(pts, {-half, r});
    append_arc(pts, {-half, 0.0}, r, pi / 2, 3 * pi / 2);
    pts.pop_back();  // same as the first point
    return Track("oval", std::move(pts), true, kLineWidth, Pose{{-0.2, -r}, 0.0});
}

Track Track::straight(double length_m) {
    std::vector<Vec2> pts{{0.0, 0.0}};
    append_segment(pts, {length_m, 0.0});
    return Track("straight", std::move(pts), false, kLineWidth, Pose{{0.05, 0.0}, 0.0});
}

Track Track::wavy() {
    constexpr double amplitude = 0.1;
    constexpr double wavelength = 1.2;
    std::vector<Vec2> pts;
    for (double x = 0.0; x <= 3.0 + 1e-9; x += kStep / 2) {
        pts.push_back({x, amplitude * std::sin(2 * std::numbers::pi * x / wavelength)});
    }
    const double slope = amplitude * 2 * std::numbers::pi / wavelength;
    return Track("wavy", std::move(pts), false, kLineWidth, Pose{{0.0, 0.0}, std::atan(slope)});
}

std::size_t Track::segment_count() const noexcept {
    return closed_ ? points_.size() : points_.size() - 1;
}

Track::Projection Track::project(Vec2 p) const {
    Projection best{std::numeric_limits<double>::infinity(), 0.0};
    for (std::size_t i = 0; i < segment_count(); ++i) {
        const Vec2 a = points_[i];
        const Vec2 b = points_[(i + 1) % points_.size()];
        const Vec2 ab = b - a;
        const double len2 = ab.dot(ab);
        const double t = len2 > 0 ? std::clamp((p - a).dot(ab) / len2, 0.0, 1.0) : 0.0;
        const Vec2 closest = a + t * ab;
        const double d = (p - closest).norm();
        if (d < best.distance) {
            best = {d, cumulative_[i] + t * std::sqrt(len2)};
        }
    }
    return best;
}

double Track::distance(Vec2 p) const { return project(p).distance; }
double Track::abscissa(Vec2 p) const { return project(p).abscissa; }

Pose Track::pose_at(double s) const {
    if (closed_) {
        s = std::fmod(s, length_);
        if (s < 0) s += length_;
    } else {
        s = std::clamp(s, 0.0, length_);
    }
    for (std::size_t i = 0; i < segment_count(); ++i) {
        const Vec2 a = points_[i];
        const Vec2 b = points_[(i + 1) % points_.size()];
        const double seg = (b - a).norm();
        const double s0 = cumulative_[i];
        if (s <= s0 + seg || i + 1 == segment_count()) {
            const double t = seg > 0 ? std::clamp((s - s0) / seg, 0.0, 1.0) : 0.0;
            return Pose{a + t * (b - a), std::atan2(b.y - a.y, b.x - a.x)};
        }
    }
    return start_;
}

}  // namespace sim
