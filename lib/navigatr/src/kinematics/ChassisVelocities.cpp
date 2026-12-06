#include "navigatr/kinematics/ChassisVelocities.hpp"
#include "navigatr/geometry/Vector.hpp"

namespace navigatr::chassis_velocities {
	double linear_speed(const ChassisVelocities &velocities) {
		return vector::magnitude({velocities.vx, velocities.vy});
	}

	ChassisVelocities add(const ChassisVelocities &a, const ChassisVelocities &b) {
		return {a.vx + b.vx, a.vy + b.vy, a.omega + b.omega};
	}

	ChassisVelocities subtract(const ChassisVelocities &a, const ChassisVelocities &b) {
		return {a.vx - b.vx, a.vy - b.vy, a.omega - b.omega};
	}

	ChassisVelocities times(const ChassisVelocities &velocities, double scaler) {
		return {velocities.vx * scaler, velocities.vy * scaler, velocities.omega * scaler};
	}

	ChassisVelocities div(const ChassisVelocities &velocities, double scaler) {
		return {velocities.vx / scaler, velocities.vy / scaler, velocities.omega / scaler};
	}

	ChassisVelocities unary_minus(const ChassisVelocities &velocities) {
		return {-velocities.vx, -velocities.vy, -velocities.omega};
	}

	ChassisVelocities field_to_robot(const ChassisVelocities &velocities, const Rotation2d &heading) {
		const Vector linear = vector::rotateBy({velocities.vx, velocities.vy}, rotation2d::inverse(heading));

		return {linear.x, linear.y, velocities.omega};
	}

	ChassisVelocities robot_to_field(const ChassisVelocities &velocities, const Rotation2d &heading) {
		const Vector linear = vector::rotateBy({velocities.vx, velocities.vy}, heading);

		return {linear.x, linear.y, velocities.omega};
	}
}
