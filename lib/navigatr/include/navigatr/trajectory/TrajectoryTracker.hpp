#pragma once

#include "Trajectory.hpp"

#include <cstddef>

namespace navigatr {
	struct HandoffConfiguration {
		double radius = 0.0;
		double position_tolerence = 0.0;
		bool use_projection_handoff = true;
	};

	struct TrajectoryTracker {
		std::size_t segment_index = 0;
		double segment_fraction = 0.0;
		double distance_along = 0.0;
		double remaining_distance = 0.0;
		double cross_track_error = 0.0;
		double distance_to_target = 0.0;
		bool at_end = false;
	};

	namespace trajectory_tracker {
		void reset(TrajectoryTracker &tracker);
		bool update(TrajectoryTracker &tracker, const Trajectory &trajectory, const Translation2d &position, const HandoffConfiguration &configuration);
	}
}
