#pragma once

#include "pros/motor_group.hpp"

namespace elevator {
	extern pros::MotorGroup leftMotors;
	extern pros::MotorGroup rightMotors;

	void set_position(double position);
	void set_position_relative(double position);
	void initialize();
	void periodic(); //Runs Periodically
	void zero(); //Zeroes the Lift
}
