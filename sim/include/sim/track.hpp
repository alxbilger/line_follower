#pragma once
// Geometry of the world: 2D points, robot pose and the line to follow.

#include <cmath>
#include <string>
#include <vector>

namespace sim {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    friend Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
    friend Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
    friend Vec2 operator*(double k, Vec2 a) { return {k * a.x, k * a.y}; }
    [[nodiscard]] double dot(Vec2 o) const { return x * o.x + y * o.y; }
    [[nodiscard]] double norm() const { return std::hypot(x, y); }
};

// Position of the middle of the wheel axle, heading in radians
// (0 = +x, counter-clockwise positive).
struct Pose {
    Vec2 position;
    double heading = 0.0;

    // Converts a point expressed in the robot frame (x forward, y left).
    [[nodiscard]] Vec2 to_world(Vec2 local) const {
        const double c = std::cos(heading);
        const double s = std::sin(heading);
        return {position.x + c * local.x - s * local.y,
                position.y + s * local.x + c * local.y};
    }
};

// A black line of constant width along a polyline.
class Track {
public:
    Track(std::string name, std::vector<Vec2> points, bool closed, double width_m, Pose start);

    // Built-in tracks.
    static Track oval();                        // 0.6 m straights, 0.25 m radius turns
    static Track straight(double length_m);     // along +x, starting at x = 0
    static Track wavy();                        // S-shaped, for fun

    [[nodiscard]] const std::string& name() const noexcept { return name_; }
    [[nodiscard]] const std::vector<Vec2>& points() const noexcept { return points_; }
    [[nodiscard]] bool closed() const noexcept { return closed_; }
    [[nodiscard]] double width() const noexcept { return width_; }
    [[nodiscard]] double length() const noexcept { return length_; }
    [[nodiscard]] Pose start() const noexcept { return start_; }

    // Distance from p to the centre line of the track.
    [[nodiscard]] double distance(Vec2 p) const;
    // Curvilinear abscissa of the closest point of the centre line.
    [[nodiscard]] double abscissa(Vec2 p) const;
    // Pose on the line at abscissa s, heading along the line.
    [[nodiscard]] Pose pose_at(double s) const;

private:
    struct Projection {
        double distance;
        double abscissa;
    };
    [[nodiscard]] Projection project(Vec2 p) const;
    [[nodiscard]] std::size_t segment_count() const noexcept;

    std::string name_;
    std::vector<Vec2> points_;
    std::vector<double> cumulative_;  // abscissa of each point
    bool closed_;
    double width_;
    double length_ = 0.0;
    Pose start_;
};

}  // namespace sim
