#include "navigatr/trajectory/TrajectoryTracker.hpp"

#include <algorithm>
#include <cmath>

namespace navigatr::trajectory_tracker {
	namespace {
		bool should_handoff(const LineSegment &segment, const Translation2d &position, const HandoffConfiguration &configuration) {
			const double length = line_segment::length(segment);
			const double radius = std::min(configuration.radius, length / 2.0);

			if (translation2d::distance(position, segment.end) <= radius) {
				return true;
			}

			const double t = line_segment::projection_fraction(segment, position);
			const double threshold = 1.0 - radius / length;
			const double cross_track_error = line_segment::cross_track_error(segment, position);
			
			return configuration.use_projection_handoff && t > threshold && std::abs(cross_track_error) <= radius;
		}
	}

	void reset(TrajectoryTracker &tracker) {
		tracker = {};
	}

	bool update(TrajectoryTracker &tracker, const Trajectory &trajectory, const Translation2d &position, const HandoffConfiguration &configuration) {
		if (
			trajectory.segments.empty() ||
			trajectory.cumulative_distances.size() != trajectory.segments.size() + 1 ||
			tracker.segment_index >= trajectory.segments.size() ||
			!std::isfinite(position.x) ||
			!std::isfinite(position.y) ||
			!std::isfinite(configuration.radius) ||
			!std::isfinite(configuration.position_tolerence) ||
			configuration.radius < 0.0 ||
			configuration.position_tolerence <= 0.0
		   ) {
			return false;
		}

		const std::size_t last_index = trajectory.segments.size() - 1;

		if (tracker.segment_index < last_index && should_handoff(trajectory.segments[tracker.segment_index], position, configuration)) {
			++tracker.segment_index;
		}

		const std::size_t i = tracker.segment_index;
		const LineSegment &segment = trajectory.segments[i];

		tracker.segment_fraction = line_segment::projection_fraction(segment, position);
		
		const double fraction = std::clamp(tracker.segment_fraction, 0.0, 1.0);
		const double segment_length = trajectory.cumulative_distances[i + 1] - trajectory.cumulative_distances[i];

		tracker.distance_along = trajectory.cumulative_distances[i] + fraction * segment_length;
		tracker.remaining_distance = trajectory::length(trajectory) - tracker.distance_along;
		tracker.cross_track_error = line_segment::cross_track_error(segment, position);
		tracker.distance_to_target = translation2d::distance(position, segment.end);
		tracker.at_end = i == last_index && tracker.distance_to_target <= configuration.position_tolerence;

		return true;
	}
}
