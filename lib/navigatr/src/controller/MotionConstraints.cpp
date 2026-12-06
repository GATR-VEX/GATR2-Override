#include "navigatr/controller/MotionConstraints.hpp"
#include "navigatr/geometry/Vector.hpp"

#include <algorithm>
#include <cmath>

namespace navigatr::motion_constraints {
	namespace {
		Vector limit_magnitude(const Vector &vector, const double maximum) {
			const double length = vector::magnitude(vector);
			
			if (length > maximum) {
				return vector::scale(vector, maximum / length);
			}

			return vector;
		}
	}

	double braking_velocity(double distance, double acceleration) {
		return std::sqrt(2.0 * acceleration * std::max(distance, 0.0));
	}

	double corner_velocity_limit(const Trajectory &trajectory, const TrajectoryTracker &tracker, const HandoffConfiguration &configuration, const MotionConstraints &constraints) {
		double limit = constraints.max_linear_velocity;
		const std::size_t first = tracker.segment_index > 0 ? tracker.segment_index - 1 : 0;

		for (std::size_t i = first; i + 1 < trajectory.segments.size(); ++i) {
			const LineSegment &incoming = trajectory.segments[i];
			const LineSegment &outgoing = trajectory.segments[i + 1];

			const double incoming_length = line_segment::length(incoming);
			const double outgoing_length = line_segment::length(outgoing);
			const double transition = std::min({
				constraints.corner_transition_distance,
				incoming_length / 2.0,
				outgoing_length / 2.0
			});

			const double corner_distance = trajectory.cumulative_distances[i + 1];

			if (i < tracker.segment_index && tracker.distance_along >= corner_distance + transition) continue;

			const Vector incoming_direction = line_segment::direction(incoming);
			const Vector outgoing_direction = line_segment::direction(outgoing);
			const double direction_change = vector::magnitude(vector::subtract(outgoing_direction, incoming_direction));

			if (direction_change < 1e-9) continue;

			const double corner_speed = std::sqrt(constraints.max_linear_acceleration * transition / direction_change);
			const double radius = std::min(configuration.radius, incoming_length / 2.0);
			const double distance_to_handoff = std::max(0.0, corner_distance - radius - tracker.distance_along);
			const double allowed = std::sqrt(corner_speed * corner_speed + 2 * constraints.max_linear_acceleration * distance_to_handoff);

			limit = std::min(limit, allowed);
		}

		return limit;
	}

	ChassisVelocities limit_velocity(const ChassisVelocities &velocities, const MotionConstraints &constraints, double remaining_distance) {
		const double max_speed = std::min(constraints.max_linear_velocity, braking_velocity(remaining_distance, constraints.max_linear_acceleration));
		const Vector linear = limit_magnitude({velocities.vx, velocities.vy}, max_speed);
		const double omega = std::clamp(velocities.omega, -constraints.max_angular_velocity, constraints.max_angular_velocity);

		return {linear.x, linear.y, omega};
	}

	ChassisAccelerations limit_acceleration(const ChassisAccelerations &accelerations, const MotionConstraints &constraints) {
		const Vector linear = limit_magnitude({accelerations.ax, accelerations.ay}, constraints.max_linear_acceleration);
		const double alpha = std::clamp(accelerations.alpha, -constraints.max_angular_acceleration, constraints.max_angular_acceleration);
		return {linear.x, linear.y, alpha};
	}
}
