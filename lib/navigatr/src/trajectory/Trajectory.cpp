#include "navigatr/trajectory/Trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace navigatr::trajectory {
	bool build(Trajectory &trajectory, const std::vector<Translation2d> &points) {
		if (points.size() < 2) return false;

		Trajectory result;
		result.segments.reserve(points.size() - 1);
		result.cumulative_distances.reserve(points.size());
		result.cumulative_distances.push_back(0.0);

		for(std::size_t i = 0; i + 1 < points.size(); ++i) {
			const LineSegment segment = {points[i], points[i + 1]};
			const double segment_length = line_segment::length(segment);

			if (!std::isfinite(segment_length) || segment_length < 1e-9) return false;

			const double total = result.cumulative_distances.back() + segment_length;
			
			if (!std::isfinite(total) || total <= result.cumulative_distances.back()) return false;

			result.segments.push_back(segment);
			result.cumulative_distances.push_back(total);
		}

		trajectory = std::move(result);
		return true;
	}

	bool samples(const Trajectory &trajectory, double distance_along, Translation2d &position) {
		if (trajectory.segments.empty() || trajectory.cumulative_distances.size() != trajectory.segments.size() + 1 || !std::isfinite(distance_along)) {
			return false;
		}

		distance_along = std::clamp(distance_along, 0.0, length(trajectory));

		for (std::size_t i = 0; i < trajectory.segments.size(); ++i) {
			const double start = trajectory.cumulative_distances[i];
			const double end = trajectory.cumulative_distances[i + 1];

			if (distance_along <= end) {
				const double t = (distance_along - start) / (end - start);
				position = line_segment::interpolate(trajectory.segments[i], t);

				return true;
			}
		}

		return false;
	}

	double length(const Trajectory &trajectory) {
		return trajectory.cumulative_distances.empty() ? 0.0 : trajectory.cumulative_distances.back();
	}
}
