#pragma once

#include "Translation2d.hpp"
#include "Rotation2d.hpp"

namespace navigatr {
	struct Pose2d {
		Translation2d translation;
		Rotation2d rotation;
	};

	namespace pose2d {
		double distance(const Pose2d &a, const Pose2d &b);

		Pose2d relative_to(const Pose2d &pose, const Pose2d &reference);

		Vector field_to_robot(const Pose2d &pose, const Vector &vector);
		Vector robot_to_field(const Pose2d &pose, const Vector &vector);
	}
}
