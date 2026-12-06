#pragma once

#include "../geometry/Rotation2d.hpp"

namespace navigatr {
	struct ChassisVelocities {
		double vx = 0.0;
		double vy = 0.0;
		double omega = 0.0;
	};

	namespace chassis_velocities {
		double linear_speed(const ChassisVelocities &velocities);

		ChassisVelocities add(const ChassisVelocities &a, const ChassisVelocities &b);
		ChassisVelocities subtract(const ChassisVelocities &a, const ChassisVelocities &b);
		ChassisVelocities times(const ChassisVelocities &velocities, double scaler);
		ChassisVelocities div(const ChassisVelocities &velocities, double scaler);

		ChassisVelocities unary_minus(const ChassisVelocities &velocities);

		ChassisVelocities field_to_robot(const ChassisVelocities &velocities, const Rotation2d &heading);
		ChassisVelocities robot_to_field(const ChassisVelocities &velocities, const Rotation2d &heading);
	}
}
