#include "navigatr/controller/HeadingProfile.hpp"

#include <cmath>
#include <utility>

namespace navigatr::heading_profile {
	bool build(HeadingProfile &profile, const std::vector<HeadingTarget> &targets, const Rotation2d &initial_rotation, double trajectory_length) {
		if (!std::isfinite(trajectory_length) || trajectory_length <= 0 || !std::isfinite(initial_rotation.radians)) return false;

		HeadingProfile result;

		if (targets.empty() || targets.front().distance_along > 0) {
			result.targets.push_back({0.0, initial_rotation});
		}

		for (const HeadingTarget &target: targets) {
			if (!std::isfinite(target.distance_along) || !std::isfinite(target.rotation.radians) || target.distance_along < 0.0 || target.distance_along > trajectory_length) return false;
			if (!result.targets.empty() && target.distance_along <= result.targets.back().distance_along) return false;

			result.targets.push_back(target);
		}

		profile = std::move(result);

		return true;
	}

	Rotation2d sample(const HeadingProfile &profile, double distance_along) {
		if (profile.targets.empty()) return {};
		if (distance_along <= profile.targets.front().distance_along) return profile.targets.front().rotation;

		for (std::size_t i = 0; i + 1 < profile.targets.size(); ++i) {
			const HeadingTarget &start = profile.targets[i];
			const HeadingTarget &end = profile.targets[i + 1];

			if (distance_along <= end.distance_along) {
				const double t = (distance_along - start.distance_along) / (end.distance_along - start.distance_along);
				return rotation2d::interpolate(start.rotation, end.rotation, t);
			}
		}

		return profile.targets.back().rotation;
	}
}
