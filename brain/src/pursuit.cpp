// pursuit.cpp

#include "pursuit.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <utility>

#include "commands/command.h"
#include "localization.h"
#include "subsystems/drivetrain.h"

namespace pursuit
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

double distance(const Point& a, const Point& b) { return std::hypot(b.x - a.x, b.y - a.y); }

// [-180, 180)
double wrapDegrees(double degrees) {
    double wrapped = std::fmod(degrees + 180.0, 360.0);
    if (wrapped < 0) {
        wrapped += 360.0;
    }
    return wrapped - 180.0;
}

Point closestOnSegment(const Point& a, const Point& b, const Point& p) {
    const double dx        = b.x - a.x;
    const double dy        = b.y - a.y;
    const double length_sq = dx * dx + dy * dy;
    const double t =
        length_sq > 0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / length_sq, 0.0, 1.0) : 0.0;
    return {a.x + t * dx, a.y + t * dy};
}

class FollowPath : public Command {
  public:
    FollowPath(Drivetrain& drivetrain, Path path, double heading, Settings settings)
        : drivetrain_(drivetrain), path_(std::move(path)), heading_(heading), settings_(settings) {}

    void initialize() override {
        const auto pose = localizer.getPose();
        route_          = path_;
        route_.insert(route_.begin(), Point{pose.x, pose.y}); // first leg starts at the robot
        segment_ = 0;
        done_    = false;
    }

    void execute() override {
        const auto  pose  = localizer.getPose();
        const Point robot{pose.x, pose.y};

        const double to_end        = distance(robot, route_.back());
        const double heading_error = wrapDegrees(heading_ - pose.heading);
        if (to_end < settings_.end_tolerance && std::abs(heading_error) < settings_.heading_tolerance) {
            done_ = true;
            return;
        }

        // Field frame, toward the carrot, slowing over the last lookahead.
        double field_x = 0;
        double field_y = 0;
        if (to_end >= settings_.end_tolerance) {
            const Point  target    = carrot(robot);
            const double to_target = distance(robot, target);
            if (to_target > 1e-6) {
                const double speed = std::clamp(settings_.max_speed * to_end / settings_.lookahead,
                                                settings_.min_speed, settings_.max_speed);
                field_x            = (target.x - robot.x) / to_target * speed;
                field_y            = (target.y - robot.y) / to_target * speed;
            }
        }

        const double heading = pose.heading * kPi / 180.0;
        const double forward = std::cos(heading) * field_x + std::sin(heading) * field_y;
        const double left    = -std::sin(heading) * field_x + std::cos(heading) * field_y;
        const double turn    = std::clamp(settings_.turn_gain * heading_error, -1.0, 1.0);
        drivetrain_.driveRobotRelative(forward, left, turn);
    }

    bool isFinished() override { return done_; }

    void end(bool /*interrupted*/) override { drivetrain_.stop(); }

    std::vector<Subsystem*> getRequirements() override { return {&drivetrain_}; }

  private:
    // The point lookahead along the route past the closest point, or the end.
    Point carrot(const Point& robot) {
        auto  best    = std::numeric_limits<double>::infinity();
        Point closest = route_[segment_];
        for (auto i = segment_; i + 1 < route_.size(); ++i) {
            const Point  c = closestOnSegment(route_[i], route_[i + 1], robot);
            const double d = distance(robot, c);
            if (d < best) {
                best     = d;
                closest  = c;
                segment_ = i;
            }
        }

        auto  remaining = settings_.lookahead;
        Point from      = closest;
        for (auto i = segment_; i + 1 < route_.size(); ++i) {
            const Point& to     = route_[i + 1];
            const double length = distance(from, to);
            if (length > 0 && length >= remaining) {
                const double f = remaining / length;
                return {from.x + (to.x - from.x) * f, from.y + (to.y - from.y) * f};
            }
            remaining -= length;
            from = to;
        }
        return route_.back();
    }

    Drivetrain& drivetrain_;
    Path        path_;
    Path        route_; // path_ with the start pose in front
    double      heading_;
    Settings    settings_;
    std::size_t segment_ = 0; // only moves forward
    bool        done_    = false;
};

} // namespace

CommandPtr follow(Drivetrain& drivetrain, Path path, double heading, Settings settings) {
    return CommandPtr(std::make_unique<FollowPath>(drivetrain, std::move(path), heading, settings));
}

} // namespace pursuit
