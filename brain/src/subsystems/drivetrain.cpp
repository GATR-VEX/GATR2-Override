#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numeric>
#include <utility>

#include "subsystems/drivetrain.h"
#include "commands/command.h"
#include "localization.h"
#include "math/math_utilities.h"
#include "pros/abstract_motor.hpp"

namespace k {
    static constexpr int FRONT_LEFT_1_ID = 2;
    static constexpr int FRONT_LEFT_2_ID = -7;

    static constexpr int FRONT_RIGHT_1_ID = -1;
    static constexpr int FRONT_RIGHT_2_ID = 4;

    static constexpr int BACK_LEFT_1_ID = -10;
    static constexpr int BACK_LEFT_2_ID = 6;

    static constexpr int BACK_RIGHT_1_ID = -5;
    static constexpr int BACK_RIGHT_2_ID = 9;

    static constexpr double VOLTAGE_LIMIT = 12000;
    static constexpr int32_t CURRENT_LIMIT = 2500;

	static constexpr double STRAFE_MULTIPLER = 1.05;

    static constexpr double PI = std::numbers::pi_v<double>;

    // Example: 4-inch wheels
    static constexpr double WHEEL_DIAMETER = 0.1016;
    static constexpr double GEAR_RATIO = 1.0;
    static constexpr double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * PI;
    static constexpr double ROTATIONS_TO_METERS = WHEEL_CIRCUMFERENCE / GEAR_RATIO;

    static constexpr double DEADBAND = 0.05;

    // Heading hold in driver control: output per rad of heading error, less
    // output per rad/s of turning, and at most HOLD_MAX. Untuned.
    static constexpr double HOLD_KP  = 2.0;
    static constexpr double HOLD_KD  = 0.15;
    static constexpr double HOLD_MAX = 0.5;

    // When the turn stick is let go, the heading to hold is taken once the
    // robot has about stopped turning, or after HOLD_SETTLE_MS.
    static constexpr double   HOLD_SETTLE_RATE = 10.0 * PI / 180.0; // rad/s
    static constexpr uint32_t HOLD_SETTLE_MS   = 300;
}

Drivetrain::Drivetrain(): 
	front_left({k::FRONT_LEFT_1_ID, k::FRONT_LEFT_2_ID}), 
	front_right({k::FRONT_RIGHT_1_ID, k::FRONT_RIGHT_2_ID}), 
	back_left({k::BACK_LEFT_1_ID, k::BACK_LEFT_2_ID}), 
	back_right({k::BACK_RIGHT_1_ID, k::BACK_RIGHT_2_ID})
{
	front_left.set_encoder_units_all(pros::MotorEncoderUnits::rotations);
	front_right.set_encoder_units_all(pros::MotorEncoderUnits::rotations);
	back_left.set_encoder_units_all(pros::MotorEncoderUnits::rotations);
	back_right.set_encoder_units_all(pros::MotorEncoderUnits::rotations);

	front_left.set_brake_mode_all(pros::MotorBrake::brake);
	front_right.set_brake_mode_all(pros::MotorBrake::brake);
	back_left.set_brake_mode_all(pros::MotorBrake::brake);
	back_right.set_brake_mode_all(pros::MotorBrake::brake);

	front_left.set_gearing_all(pros::MotorGears::blue);
	front_right.set_gearing_all(pros::MotorGears::blue);
	back_left.set_gearing_all(pros::MotorGears::blue);
	back_right.set_gearing_all(pros::MotorGears::blue);

	front_left.set_voltage_limit_all(k::VOLTAGE_LIMIT);
	front_right.set_voltage_limit_all(k::VOLTAGE_LIMIT);
	back_left.set_voltage_limit_all(k::VOLTAGE_LIMIT);
	back_right.set_voltage_limit_all(k::VOLTAGE_LIMIT);

	front_left.set_current_limit_all(k::VOLTAGE_LIMIT);
	front_right.set_current_limit_all(k::CURRENT_LIMIT);
	back_left.set_current_limit(k::CURRENT_LIMIT);
	back_right.set_current_limit_all(k::CURRENT_LIMIT);

	resetHeading();
}

namespace {
    double average(const std::vector<double>& values) {
        if (values.empty()) {
            return std::numeric_limits<double>::quiet_NaN();
        }

        for (const double value : values) {
            if (!std::isfinite(value)) {
                return std::numeric_limits<double>::quiet_NaN();
            }
        }

        return std::accumulate(values.begin(), values.end(), 0.0) / values.size();
    }

    double applyDeadband(double value) {
        if (!std::isfinite(value)) return 0.0;

        value = std::clamp(value, -1.0, 1.0);

        if (std::abs(value) <= k::DEADBAND) {
            return 0.0;
        }

        return std::copysign((std::abs(value) - k::DEADBAND) / (1.0 - k::DEADBAND), value);
    }
}

void Drivetrain::setVoltage(double fl, double fr, double bl, double br) {
    if (pros::competition::is_disabled() || !std::isfinite(fl) || !std::isfinite(fr) || !std::isfinite(bl) || !std::isfinite(br)) {
        stop();
        return;
    }

    const auto toMillivolts = [](double volts) {
        return static_cast<int32_t>(
            std::clamp(volts * 1000.0, -k::VOLTAGE_LIMIT, k::VOLTAGE_LIMIT)
        );
    };

    front_left.move_voltage(toMillivolts(fl));
    front_right.move_voltage(toMillivolts(fr));
    back_left.move_voltage(toMillivolts(bl));
    back_right.move_voltage(toMillivolts(br));
}

void Drivetrain::stop() {
    front_left.brake();
    front_right.brake();
    back_left.brake();
    back_right.brake();
}

void Drivetrain::driveRobotRelative(double x, double y, double omega) {
	y *= k::STRAFE_MULTIPLER;

    double fl = x - y - omega;
    double fr = x + y + omega;
    double bl = x + y - omega;
    double br = x - y + omega;

    const double maximum = std::max({
        1.0,
        std::abs(fl),
        std::abs(fr),
        std::abs(bl),
        std::abs(br)
    });

    const double scale = k::VOLTAGE_LIMIT / (1000.0 * maximum);

    setVoltage(fl * scale, fr * scale, bl * scale, br * scale);
}

void Drivetrain::driveFieldRelative(double x, double y, double omega) {
    if (!std::isfinite(heading)) {
        stop();
        return;
    }

    const double cos_theta = std::cos(heading);
    const double sin_theta = std::sin(heading);

    const double robot_x = x * cos_theta + y * sin_theta;
    const double robot_y = -x * sin_theta + y * cos_theta;

    driveRobotRelative(robot_x, robot_y, omega);
}

void Drivetrain::periodic() {
    front_left_position = average(front_left.get_position_all()) * k::ROTATIONS_TO_METERS;
    front_right_position = average(front_right.get_position_all()) * k::ROTATIONS_TO_METERS;
    back_left_position = average(back_left.get_position_all()) * k::ROTATIONS_TO_METERS;
    back_right_position = average(back_right.get_position_all()) * k::ROTATIONS_TO_METERS;

    front_left_velocity = average(front_left.get_actual_velocity_all()) * k::ROTATIONS_TO_METERS / 60.0;
    front_right_velocity = average(front_right.get_actual_velocity_all()) * k::ROTATIONS_TO_METERS / 60.0;
    back_left_velocity = average(back_left.get_actual_velocity_all()) * k::ROTATIONS_TO_METERS / 60.0;
    back_right_velocity = average(back_right.get_actual_velocity_all()) * k::ROTATIONS_TO_METERS / 60.0;

    heading = core::wrap_angle(localizer.getHeading() * k::PI / 180.0 - heading_offset);
    angular_velocity = localizer.getVelocity().turn * k::PI / 180.0;
}

void Drivetrain::periodicAfterScheduler() {}

double Drivetrain::getHeading() const {
    return heading;
}

double Drivetrain::getAngularVelocity() const {
    return angular_velocity;
}

void Drivetrain::resetHeading() {
    // Only the driver's forward; the localizer's pose is left alone.
    heading_offset = localizer.getHeading() * k::PI / 180.0;
    heading = 0.0;
    holding = false;
}

// Driver control. While the turn stick is centred and the robot drives, turns
// back to the heading it settled on when the stick was let go. Standing still
// it holds nothing, so a push just moves the heading it will keep.
double Drivetrain::holdHeading(double omega, bool translating) {
    const uint32_t now = pros::millis();
    if (omega != 0.0 || !std::isfinite(heading) || !std::isfinite(angular_velocity)) {
        holding     = false;
        released_at = now;
        return omega;
    }

    if (!holding) {
        const bool settled = std::abs(angular_velocity) < k::HOLD_SETTLE_RATE || now - released_at >= k::HOLD_SETTLE_MS;
        if (!settled) {
            return 0.0;
        }
        holding = true;
    }

    if (!translating) {
        held_heading = heading;
        return 0.0;
    }

    const double error = core::wrap_angle(held_heading - heading);
    return std::clamp(k::HOLD_KP * error - k::HOLD_KD * angular_velocity, -k::HOLD_MAX, k::HOLD_MAX);
}

CommandPtr Drivetrain::zeroHeading() {
    return runOnce([this] {
        resetHeading();
    });
}

CommandPtr Drivetrain::teleopDrive(
    std::function<double()> x,
    std::function<double()> y,
    std::function<double()> omega,
    std::function<bool()> field_relative,
    std::function<bool()> hold_heading
) {
    return runEnd(
        [this, x = std::move(x), y = std::move(y), omega = std::move(omega), field_relative = std::move(field_relative), hold_heading = std::move(hold_heading)]{
            if (pros::competition::is_disabled() ||
                pros::competition::is_autonomous()) {
                stop();
                return;
            }

            const double vx = applyDeadband(x());
            const double vy = applyDeadband(y());
            double rotation = applyDeadband(omega());
            if (hold_heading()) {
                rotation = holdHeading(rotation, vx != 0.0 || vy != 0.0);
            }

            if (field_relative()) {
                driveFieldRelative(vx, vy, rotation);
            } else {
                driveRobotRelative(vx, vy, rotation);
            }
        },
        [this] {
            stop();
            holding = false;
        }
    );
}

// Pure pursuit ---------------------------------------------------------------

namespace {
    double distance(const pursuit::Point& a, const pursuit::Point& b) { return std::hypot(b.x - a.x, b.y - a.y); }

    // [-180, 180)
    double wrapDegrees(double degrees) {
        double wrapped = std::fmod(degrees + 180.0, 360.0);
        if (wrapped < 0) {
            wrapped += 360.0;
        }
        return wrapped - 180.0;
    }

    pursuit::Point closestOnSegment(const pursuit::Point& a, const pursuit::Point& b, const pursuit::Point& p) {
        const double dx        = b.x - a.x;
        const double dy        = b.y - a.y;
        const double length_sq = dx * dx + dy * dy;
        const double t =
            length_sq > 0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / length_sq, 0.0, 1.0) : 0.0;
        return {a.x + t * dx, a.y + t * dy};
    }
}

class Drivetrain::FollowPath : public Command {
  public:
    FollowPath(Drivetrain& drivetrain, pursuit::Path path, double heading, pursuit::Settings settings)
        : drivetrain_(drivetrain), path_(std::move(path)), heading_(heading), settings_(settings) {}

    void initialize() override {
        const auto pose = localizer.getPose();
        route_          = path_;
        route_.insert(route_.begin(), pursuit::Point{pose.x, pose.y}); // first leg starts at the robot
        segment_ = 0;
        done_    = false;
    }

    void execute() override {
        const auto           pose = localizer.getPose();
        const pursuit::Point robot{pose.x, pose.y};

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
            const pursuit::Point target    = carrot(robot);
            const double         to_target = distance(robot, target);
            if (to_target > 1e-6) {
                const double speed = std::clamp(settings_.max_speed * to_end / settings_.lookahead,
                                                settings_.min_speed, settings_.max_speed);
                field_x            = (target.x - robot.x) / to_target * speed;
                field_y            = (target.y - robot.y) / to_target * speed;
            }
        }

        const double heading = pose.heading * k::PI / 180.0;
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
    pursuit::Point carrot(const pursuit::Point& robot) {
        auto           best    = std::numeric_limits<double>::infinity();
        pursuit::Point closest = route_[segment_];
        for (auto i = segment_; i + 1 < route_.size(); ++i) {
            const pursuit::Point c = closestOnSegment(route_[i], route_[i + 1], robot);
            const double         d = distance(robot, c);
            if (d < best) {
                best     = d;
                closest  = c;
                segment_ = i;
            }
        }

        auto           remaining = settings_.lookahead;
        pursuit::Point from      = closest;
        for (auto i = segment_; i + 1 < route_.size(); ++i) {
            const pursuit::Point& to     = route_[i + 1];
            const double          length = distance(from, to);
            if (length > 0 && length >= remaining) {
                const double f = remaining / length;
                return {from.x + (to.x - from.x) * f, from.y + (to.y - from.y) * f};
            }
            remaining -= length;
            from = to;
        }
        return route_.back();
    }

    Drivetrain&       drivetrain_;
    pursuit::Path     path_;
    pursuit::Path     route_; // path_ with the start pose in front
    double            heading_;
    pursuit::Settings settings_;
    std::size_t       segment_ = 0; // only moves forward
    bool              done_    = false;
};

CommandPtr Drivetrain::followPath(pursuit::Path path, double heading, pursuit::Settings settings) {
    return CommandPtr(std::make_unique<FollowPath>(*this, std::move(path), heading, settings));
}
