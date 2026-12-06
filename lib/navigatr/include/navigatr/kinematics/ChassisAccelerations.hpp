#pragma once

#include "ChassisVelocities.hpp"
#include "../geometry/Rotation2d.hpp"

namespace navigatr {
	struct ChassisAccelerations {
		double ax = 0.0;
		double ay = 0.0;
		double alpha = 0.0;
	};

	namespace chassis_accelerations {
		double linear_acceleration(const ChassisAccelerations &accelerations);

		ChassisAccelerations add(const ChassisAccelerations &a, const ChassisAccelerations &b);
		ChassisAccelerations subtract(const ChassisAccelerations &a, const ChassisAccelerations &b);
		ChassisAccelerations times(const ChassisAccelerations &accelerations, double scaler);
		ChassisAccelerations div(const ChassisAccelerations &accelerations, double scaler);
		ChassisAccelerations unary_minus(const ChassisAccelerations &accelerations);

		ChassisAccelerations from_velocities(const ChassisVelocities &previous, const ChassisVelocities &current, double period);
		ChassisVelocities integrate(const ChassisVelocities &velocities, const ChassisAccelerations &accelerations, double period);

		ChassisAccelerations field_to_robot(const ChassisAccelerations &accelerations, const Rotation2d &heading);
		ChassisAccelerations robot_to_field(const ChassisAccelerations &accelerations, const Rotation2d &heading);
	}
}
