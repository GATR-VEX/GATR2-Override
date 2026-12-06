#include "navigatr/controller/Controllers.hpp"

#include <algorithm>
#include <cmath>

namespace navigatr::controller {
	double rotation(const Rotation2d &current, const Rotation2d &target, double kp) {
		const Rotation2d error = rotation2d::difference(current, target);
		return kp * error.radians;
	}

	Vector translation(const LineSegment &segment, const TrajectoryTracker &tracker, const HandoffConfiguration &configuration, double kp, double max_velocity, bool final_segment) {
		const double length = line_segment::length(segment);
		const double error = (1.0 - tracker.segment_fraction) * length;
		const double radius = std::min(configuration.radius, length / 2.0);

		double speed = kp * error;

		if (!final_segment && error > 0 && configuration.use_projection_handoff && std::abs(tracker.cross_track_error) <= radius) {
			speed = max_velocity;
		}

		speed = std::clamp(speed, -max_velocity, max_velocity);

		return vector::scale(line_segment::direction(segment), speed);
	}

	Vector cross_track(const LineSegment &segment, double error, double kp) {
		const Vector direction = line_segment::direction(segment);
		const Vector left_normal{-direction.y, direction.x};

		return vector::scale(left_normal, -kp * error);
	}
}
