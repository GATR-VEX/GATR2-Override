#pragma once

#include "../geometry/LineSegment.hpp"

#include <vector>

namespace navigatr {
	struct Trajectory {
		std::vector<LineSegment> segments;
		std::vector<double> cumulative_distances;
	};

	namespace trajectory {
		bool build(Trajectory &trajectory, const std::vector<Translation2d> &points);
		bool samples(const Trajectory &trajectory, double distance_along, Translation2d &position);
		double length(const Trajectory &trajectory);
	}
}
