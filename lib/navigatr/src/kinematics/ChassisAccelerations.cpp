#include "navigatr/kinematics/ChassisAccelerations.hpp"
#include "navigatr/geometry/Vector.hpp"

namespace navigatr::chassis_accelerations {
	double linear_acceleration(const ChassisAccelerations &accelerations) {
		return vector::magnitude({accelerations.ax, accelerations.ay});
	}

	ChassisAccelerations add(const ChassisAccelerations &a, const ChassisAccelerations &b) {
		return {a.ax + b.ax, a.ay + b.ay, a.alpha + b.alpha};
	}

	ChassisAccelerations subtract(const ChassisAccelerations &a, const ChassisAccelerations &b) {
		return {a.ax - b.ax, a.ay - b.ay, a.alpha - b.alpha};
	}

	ChassisAccelerations times(const ChassisAccelerations &accelerations, double scaler) {
		return {accelerations.ax * scaler, accelerations.ay * scaler, accelerations.alpha * scaler};
	}

	ChassisAccelerations div(const ChassisAccelerations &accelerations, double scaler) {
		return {accelerations.ax / scaler, accelerations.ay / scaler, accelerations.alpha / scaler};
	}

	ChassisAccelerations unary_minus(const ChassisAccelerations &accelerations) {
		return {-accelerations.ax, -accelerations.ay, -accelerations.alpha};
	}

	ChassisAccelerations from_velocities(const ChassisVelocities &previous, const ChassisVelocities &current, double period) {
		return {
			(current.vx - previous.vx) / period,
			(current.vy - previous.vy) / period,
			(current.omega - previous.omega) / period
		};
	}

	ChassisVelocities integrate(const ChassisVelocities &velocities, const ChassisAccelerations &accelerations, double period) {
		return {
			velocities.vx * accelerations.ax * period,
			velocities.vy * accelerations.ay * period,
			velocities.omega * accelerations.alpha * period
		};
	}

	ChassisAccelerations field_to_robot(const ChassisAccelerations &accelerations, const Rotation2d &heading) {
		const Vector linear = vector::rotateBy({accelerations.ax, accelerations.ay}, rotation2d::inverse(heading));

		return {linear.x, linear.y, accelerations.alpha};
	}

	ChassisAccelerations robot_to_field(const ChassisAccelerations &accelerations, const Rotation2d &heading) {
		const Vector linear = vector::rotateBy({accelerations.ax, accelerations.ay}, heading);

		return {linear.x, linear.y, accelerations.alpha};
	}
}
