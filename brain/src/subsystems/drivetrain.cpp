#include <cmath>
#include <numeric>

#include "subsystems/drivetrain.h"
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

    static constexpr int IMU_ID = 13;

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
}

Drivetrain::Drivetrain(): 
	front_left({k::FRONT_LEFT_1_ID, k::FRONT_LEFT_2_ID}), 
	front_right({k::FRONT_RIGHT_1_ID, k::FRONT_RIGHT_2_ID}), 
	back_left({k::BACK_LEFT_1_ID, k::BACK_LEFT_2_ID}), 
	back_right({k::BACK_RIGHT_1_ID, k::BACK_RIGHT_2_ID}),
	imu(k::IMU_ID)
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

	heading = std::numeric_limits<double>::quiet_NaN();

    if (imu.reset(true) == 1) {
        resetHeading();
    }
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

    const double new_heading = -imu.get_rotation() * k::PI / 180.0;
    const uint32_t now = pros::millis();
    const double dt = (now - last_heading_time) / 1000.0;

    if (std::isfinite(new_heading) &&
        std::isfinite(heading) &&
        dt > 0.0) {

        angular_velocity = (new_heading - heading) / dt;
    } else {
        angular_velocity = std::numeric_limits<double>::quiet_NaN();
    }

    heading = new_heading;
    last_heading_time = now;
}

void Drivetrain::periodicAfterScheduler() {}

double Drivetrain::getHeading() const {
    return heading;
}

double Drivetrain::getAngularVelocity() const {
    return angular_velocity;
}

void Drivetrain::resetHeading() {
    if (imu.tare_rotation() == 1) {
        heading = 0.0;
        angular_velocity = 0.0;
        last_heading_time = pros::millis();
    }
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
    std::function<bool()> field_relative
) {
    return runEnd(
        [this, x = std::move(x), y = std::move(y), omega = std::move(omega), field_relative = std::move(field_relative)]{
            if (pros::competition::is_disabled() ||
                pros::competition::is_autonomous()) {
                stop();
                return;
            }

            const double vx = applyDeadband(x());
            const double vy = applyDeadband(y());
            const double rotation = applyDeadband(omega());

            if (field_relative()) {
                driveFieldRelative(vx, vy, rotation);
            } else {
                driveRobotRelative(vx, vy, rotation);
            }
        },
        [this] {
            stop();
        }
    );
}
