#include "subsystems/arm.h"

#include <algorithm>
#include <numbers>
#include <cmath>

#include "math/math_utilities.h"
#include "commands/commands.h"
#include "commands/functional_command.h"
#include "pros/screen.h"
#include "pros/screen.hpp"

namespace k {
	static constexpr int LEFT_MOTOR_ID = 13;
	static constexpr int RIGHT_MOTOR_ID = 14;

	static constexpr double VOLTAGE_LIMIT = 12000;
	static constexpr int32_t CURRENT_LIMIT = 3000;

	static constexpr double GEAR_RATIO = (32.0 / 16.0);
	static constexpr double PI = std::numbers::pi_v<double>;

	constexpr double INITIAL_POSITION = -125.0 * PI / 180.0;
    constexpr double STOW_POSITION = INITIAL_POSITION;

	constexpr double MIN_POSITION = INITIAL_POSITION;
    constexpr double MAX_POSITION = PI;

	static constexpr double POSITION_TOLERANCE = 5.0 * PI / 180.0;
	static constexpr double VELOCITY_TOLERANCE = 5.0 * PI / 180.0;

	constexpr int32_t MAX_VELOCITY = 100;
}

Arm::Arm(): motors({k::LEFT_MOTOR_ID, /*k::RIGHT_MOTOR_ID*/}) {
	motors.set_encoder_units(pros::MotorEncoderUnits::rotations);
	motors.set_brake_mode_all(pros::MotorBrake::hold);
	motors.set_gearing_all(pros::MotorGears::red);
	motors.set_voltage_limit_all(k::VOLTAGE_LIMIT);
	motors.set_current_limit_all(k::CURRENT_LIMIT);
	motors.set_zero_position_all(-0.694444);
}

void Arm::setVoltage(double volts) {
	if (!std::isfinite(volts) || volts == 0.0) {
		motors.brake();
		return;
	}

	motors.move_voltage(static_cast<int32_t>(std::clamp(volts * 1000, -k::VOLTAGE_LIMIT, k::VOLTAGE_LIMIT)));
}

double Arm::getRawPosition(std::vector<double> positions) {
	double position;
	core::average_finite(positions, position);

	return position;
}

double Arm::getRawVelocity(std::vector<double> velocities) {
	double velocity;
	core::average_finite(velocities, velocity);

	return velocity;
}

void Arm::periodic() {
	current_position = motors.get_position(0) * 2.0 * k::PI / k::GEAR_RATIO;
    current_velocity = getRawVelocity(motors.get_actual_velocity_all()) * 2.0 * k::PI / (k::GEAR_RATIO);
}

void Arm::periodicAfterScheduler() {
	pros::screen::print(pros::E_TEXT_MEDIUM, 6, "Arm Position ahhhh %.2f", current_position);
	pros::screen::print(pros::E_TEXT_MEDIUM, 7, "Arm motor 13 current, %.2f", motors.get_current_draw(0));
}

double Arm::getPosition() const {
	return current_position;
}

double Arm::getVelocity() const {
	return current_velocity;
}

bool Arm::atTargetPosition() const {
    return std::isfinite(current_position) &&
           std::isfinite(current_velocity) &&
           std::isfinite(target_position) &&
           std::abs(target_position - current_position) <= k::POSITION_TOLERANCE &&
           std::abs(current_velocity) <= k::VELOCITY_TOLERANCE;
}

CommandPtr Arm::stow() {
	return runToPosition(k::MIN_POSITION);
}

CommandPtr Arm::runToPosition(double radians) {
    return CommandPtr(
        std::make_unique<FunctionalCommand>(
            [this, radians] {
                target_position = radians;
                const double rotations = (target_position) * k::GEAR_RATIO / (2.0 * k::PI);
                motors.move_absolute(rotations, k::MAX_VELOCITY);
            },
            nullptr,
            nullptr,
            [this] {
                return atTargetPosition();
            },
            commands::Requirements{this}
        )
    );
}
