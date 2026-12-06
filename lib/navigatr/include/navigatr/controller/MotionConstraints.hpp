#pragma once

#include "../trajectory/TrajectoryTracker.hpp"
#include "../kinematics/ChassisVelocities.hpp"
#include "../kinematics/ChassisAccelerations.hpp"

namespace navigatr {
	struct MotionConstraints {
		double max_linear_velocity = 0.0;
		double max_linear_acceleration = 0.0;
		double max_angular_velocity = 0.0;
		double max_angular_acceleration = 0.0;
		double corner_transition_distance = 0.0;
	};

	namespace motion_constraints {
		double braking_velocity(double distance, double acceleration);
		double corner_velocity_limit(const Trajectory &trajectory, const TrajectoryTracker &tracker, const HandoffConfiguration &configuration, const MotionConstraints &constraints);

		ChassisVelocities limit_velocity(const ChassisVelocities &desired, const MotionConstraints &constraints, double remaining_distance);
		ChassisAccelerations limit_acceleration(const ChassisAccelerations &desired, const MotionConstraints &constraints);
	}
}
