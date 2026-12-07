#pragma once

#include "pros/motor_group.hpp"

namespace elevator {
	extern pros::MotorGroup motors;

	void set_position(double position);
	void initialize();
	void periodic();
}
