#pragma once

#include "../trajectory/TrajectoryTracker.hpp"
#include "../geometry/Rotation2d.hpp"

namespace navigatr {
	struct ControllerGains {
		double translation_kp = 0.0;
		double cross_track_kp = 0.0;
		double rotation_kp = 0.0;
	};

	namespace controller {
		double rotation(const Rotation2d &current, const Rotation2d &target, double kp);

		Vector translation(const LineSegment &segment, const TrajectoryTracker &tracker, const HandoffConfiguration &configuration, double kp, double max_velocity, bool final_segment);
		Vector cross_track(const LineSegment &segment, double error, double kp);
	}
}
