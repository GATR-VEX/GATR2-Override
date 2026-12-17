#include "subsystems/manipulator.h"
#include "pros/abstract_motor.hpp"
#include "math/math_utilities.h"
#include <numbers>
#include "commands/functional_command.h"
#include "pros/screen.hpp"
#include "pros/screen.h"

namespace k {
	// The end effector is a differential, driven here as two separate motors held
	// in brake hold, as on main. Pivot was 18 and roller 17; which is which on
	// 15 and 16 is unconfirmed.
	static constexpr int PIVOT_MOTOR_ID = 16;
	static constexpr int ROLLER_MOTOR_ID = 15;

	static constexpr double PIVOT_GEAR_RATIO = (24.0 / 20.0) * 1.5;
	static constexpr double ROLLER_GEAR_RATIO = (60.0 / 20.0);
	static constexpr double PI = std::numbers::pi_v<double>;

	static constexpr double PIVOT_VOLTAGE_LIMIT = 12000;
	static constexpr double ROLLER_VOLTAGE_LIMIT = 12000;

	static constexpr double PIVOT_CURRENT_LIMIT = 2000;
	static constexpr double ROLLER_CURRENT_LIMIT = 3000;

	static constexpr double PIVOT_MAXIMUM_VELOCITY = 150;

	static constexpr double PIVOT_POSITION_TOLERANCE = 5.0 * PI / 180.0;
    static constexpr double PIVOT_VELOCITY_TOLERANCE = 5.0 * PI / 180.0;
    static constexpr double ROLLER_DIRECTION_DEADZONE = 5.0 * PI / 180.0;	
}

Manipulator::Manipulator(): pivot(k::PIVOT_MOTOR_ID), roller(k::ROLLER_MOTOR_ID) {
	pivot.set_encoder_units(pros::MotorEncoderUnits::rotations);
	pivot.set_brake_mode(pros::MotorBrake::hold);
	pivot.set_gearing(pros::MotorGears::green);
	pivot.set_voltage_limit(k::PIVOT_VOLTAGE_LIMIT);
	pivot.set_current_limit(k::PIVOT_CURRENT_LIMIT);
	pivot.tare_position_all();

	roller.set_encoder_units(pros::MotorEncoderUnits::rotations);
	roller.set_brake_mode(pros::MotorBrake::hold);
	roller.set_gearing(pros::MotorGears::green);
	roller.set_voltage_limit(k::ROLLER_VOLTAGE_LIMIT);
	roller.set_current_limit(k::ROLLER_CURRENT_LIMIT);
}

void Manipulator::setPivotVoltage(double volts) {
	if (!std::isfinite(volts) || volts == 0.0) {
		pivot.brake();
		return;
	}

	pivot.move_voltage(static_cast<int32_t>(std::clamp(volts * 1000, -k::PIVOT_VOLTAGE_LIMIT, k::PIVOT_VOLTAGE_LIMIT)));
	pivot_target_dirty = true;
}

void Manipulator::setRollerVoltage(double volts) {
    if (!std::isfinite(volts) || !std::isfinite(pivot_current_position) || volts == 0.0) {
        roller.brake();
        return;
    }

    const double output = volts * getRollerDirection() * 1000.0;

    roller.move_voltage(static_cast<int32_t>(
        std::clamp(output, -k::ROLLER_VOLTAGE_LIMIT, k::ROLLER_VOLTAGE_LIMIT)
    ));
}

void Manipulator::periodic() {
    pivot_current_position = pivot.get_position() * 2.0 * k::PI / k::PIVOT_GEAR_RATIO;
    pivot_current_velocity = pivot.get_actual_velocity() * 2.0 * k::PI / k::PIVOT_GEAR_RATIO;
    roller_current_velocity = roller.get_actual_velocity() * 2.0 * k::PI / k::ROLLER_GEAR_RATIO;

    if (pros::competition::is_disabled()) {
        if (std::isfinite(pivot_current_position)) {
            pivot_target_position = pivot_current_position;
        }

        pivot_target_dirty = true;
    }
}

void Manipulator::periodicAfterScheduler() {
    if (pros::competition::is_disabled()) return;

    if (!std::isfinite(pivot_current_position) || !std::isfinite(pivot_current_velocity) || !std::isfinite(pivot_target_position)) {
        pivot.brake();
        roller.brake();

        pivot_target_dirty = true;
        return;
    }

    if (pivot_target_dirty) {
        const double rotations = pivot_target_position * k::PIVOT_GEAR_RATIO / (2.0 * k::PI);

        if (pivot.move_absolute(rotations, k::PIVOT_MAXIMUM_VELOCITY) == 1) {
            pivot_target_dirty = false;
        } else {
            pivot.brake();
            roller.brake();
        }
    }

	pros::screen::print(pros::E_TEXT_MEDIUM, 3, "roller dir %.2f", getRollerDirection());
}

double Manipulator::getPivotPosition() const {
    return core::wrap_angle(pivot_current_position);
}

double Manipulator::getPivotPositionContinuous() const {
    return pivot_current_position;
}

double Manipulator::getPivotVelocity() const {
    return pivot_current_velocity;
}

double Manipulator::getRollerVelocity() const {
    return roller_current_velocity;
}

void Manipulator::setTargetPosition(double radians) {
    if (!std::isfinite(radians) || !std::isfinite(pivot_current_position)) {
        return;
    }

    const double error = core::wrap_angle(radians - getPivotPosition());

    pivot_target_position = pivot_current_position + error;
    pivot_target_dirty = true;
}

bool Manipulator::atTargetPosition() const {
    return !pivot_target_dirty &&
        std::isfinite(pivot_current_position) &&
        std::isfinite(pivot_current_velocity) &&
        std::abs(pivot_target_position - pivot_current_position) <= k::PIVOT_POSITION_TOLERANCE &&
        std::abs(pivot_current_velocity) <= k::PIVOT_VELOCITY_TOLERANCE;
}

int Manipulator::getRollerDirection() const {
    return std::cos(getPivotPosition() - k::PI / 4.0) >= 0.0 ? 1 : -1;
}

CommandPtr Manipulator::runPivotToPosition(double radians) {
    return CommandPtr(
        std::make_unique<FunctionalCommand>(
            [this, radians] {
                setTargetPosition(radians);
            },
            nullptr,
            [this](bool interrupted) {
                if (interrupted && std::isfinite(pivot_current_position)) {
                    pivot_target_position = pivot_current_position;
                    pivot_target_dirty = true;
                }
            },
            [this, radians] {
                return std::isfinite(radians) &&
                    atTargetPosition() &&
                    std::abs(core::wrap_angle(radians - getPivotPosition())) <= k::PIVOT_POSITION_TOLERANCE;
            },
            commands::Requirements{this}
        )
    );
}

CommandPtr Manipulator::runRollerVoltage(double volts) {
    return runEnd(
        [this, volts] {
            setRollerVoltage(volts);
        },
        [this] {
            setRollerVoltage(0.0);
        }
    );
}
