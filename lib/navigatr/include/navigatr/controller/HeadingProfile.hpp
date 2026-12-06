#pragma once

#include "../geometry/Rotation2d.hpp"

#include <vector>

namespace navigatr {
	struct HeadingTarget {
		double distance_along = 0.0;
		Rotation2d rotation;
	};

	struct HeadingProfile {
		std::vector<HeadingTarget> targets;
	};

	namespace heading_profile {
		bool build(HeadingProfile &profile, const std::vector<HeadingTarget> &targets, const Rotation2d &initial_rotation, double trajectory_length);
		Rotation2d sample(const HeadingProfile &profile, double distance_along);
	}
}
