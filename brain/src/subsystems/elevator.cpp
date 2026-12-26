#include "commands/functional_command.h"
#include "commands/commands.h"
#include "subsystems/elevator.h"
#include "pros/abstract_motor.hpp"
#include "pros/misc.hpp"
#include "pros/screen.h"
#include "pros/screen.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace k {
	constexpr static double SPOOL_RADIUS = 0.50;
	constexpr static double PI = std::numbers::pi_v<double>;

	constexpr static double MINIMUM_POSITION = 0.25;
	constexpr static double MAXIMUM_POSITION = 26.0;

	constexpr static double MAX_VELOCITY = 500;

	constexpr double POSITION_TOLERANCE = 0.25;
    constexpr double VELOCITY_TOLERANCE = 0.1;
}

Elevator::Elevator(): motors({-11, 12, -8, 3}) {
	motors.set_encoder_units_all(pros::MotorEncoderUnits::rotations);
	motors.set_brake_mode_all(pros::MotorBrake::hold);
	motors.set_gearing_all(pros::MotorGears::blue);
	motors.set_voltage_limit_all(12000);
	motors.set_current_limit_all(3000);
}

void Elevator::setVoltage(double volts) {
	if (!std::isfinite(volts) || volts == 0.0) {
        motors.brake();
        return;
    }

    motors.move_voltage(static_cast<int32_t>(std::clamp(volts * 1000.0, -12000.0, 12000.0)));
}

double Elevator::getRawPosition(std::vector<double> positions) {
	double sum = 0.0;
	int count = 0.0;

	for (const double position: positions) {
		if (std::isfinite(position)) {
			sum += position;
			++count;
		}
	}

	if (count == 0) return 0.0;
	return sum / count;
}

double Elevator::getRawVelocity(std::vector<double> velocities) {
	double sum = 0.0;
	int count = 0;

	for (const double velocity: velocities) {
		if (std::isfinite(velocity)) {
			sum += velocity;
			++count;
		}
	}

	if (count == 0) return 0.0;
	return sum / count;
}

void Elevator::periodic() {
	current_position = getRawPosition(motors.get_position_all()) * k::SPOOL_RADIUS * 2 * 3.14;
	current_velocity = getRawVelocity(motors.get_actual_velocity_all()) * k::SPOOL_RADIUS * 2 * 3.14;
}

void Elevator::periodicAfterScheduler() {
	pros::screen::print(pros::E_TEXT_MEDIUM, 1, "Elevator Position Inches: %.2f", current_position);
	pros::screen::print(pros::E_TEXT_MEDIUM, 2, "Elevator Postion Motor Rotations: %.2f", motors.get_position());
}

double Elevator::getPosition() {
	return current_position;
}

double Elevator::getVelocity() {
	return current_velocity;
}

bool Elevator::atTargetPosition() const {
    return zeroed &&
        std::isfinite(target_position) &&
        std::isfinite(current_position) &&
        std::isfinite(current_velocity) &&
        std::abs(target_position - current_position) <= k::POSITION_TOLERANCE &&
        std::abs(current_velocity) <= k::VELOCITY_TOLERANCE;
}

CommandPtr Elevator::stow() {
	return runToPosition(0);
}

CommandPtr Elevator::manual(std::function<bool()> raise, std::function<bool()> lower) {
	return runEnd([this, raise = std::move(raise), lower = std::move(lower)] {
		if (pros::competition::is_autonomous()) {
			return; // Do not run this default command during autonomous
		}

		const int direction = static_cast<int>(raise()) - static_cast<int>(lower());
		
		if (!zeroed || !std::isfinite(current_position)) {
			setVoltage(0.0);
		} else if (direction > 0 && current_position < k::MAXIMUM_POSITION) {
			setVoltage(12.0);
		} else if (direction < 0 && current_position > k::MINIMUM_POSITION) {
			setVoltage(-12.0);
		} else {
			setVoltage(0);
		}
	}, [this] {
        setVoltage(0);
    });
}

CommandPtr Elevator::runToPosition(double position) {
    return CommandPtr(
        std::make_unique<FunctionalCommand>(
            [this, position] {
                target_position = std::numeric_limits<double>::quiet_NaN();

                if (!zeroed || !std::isfinite(position) || !std::isfinite(current_position) || position < k::MINIMUM_POSITION || position > k::MAXIMUM_POSITION) {
                    setVoltage(0.0);
                    return;
                }

                const double rotations = position / (2 * k::PI * k::SPOOL_RADIUS);

                if (motors.move_absolute(rotations, k::MAX_VELOCITY) == 1) {
                    target_position = position;
                } else {
                    setVoltage(0.0);
                }
            },
            [this] {
                if (!std::isfinite(current_position) || !std::isfinite(current_velocity) || !std::isfinite(target_position)) {
                    target_position = std::numeric_limits<double>::quiet_NaN();
                    setVoltage(0.0);
                }
            },
            [this](bool interrupted) {
                setVoltage(0.0);
            },
            [this] {
                return atTargetPosition();
            },
            commands::Requirements{this}
        )
    );
}
