#include "navigatr/geometry/Pose2d.hpp"

namespace navigatr::pose2d {
	double distance(const Pose2d &a, const Pose2d &b) {
		return translation2d::distance(a.translation, b.translation);
	}

	Pose2d relative_to(const Pose2d &pose, const Pose2d &reference) {
		const Vector delta = translation2d::displacement(reference.translation, pose.translation);
		const Vector relative_translation = field_to_robot(reference, delta);
		const Rotation2d relative_rotation = rotation2d::difference(reference.rotation, pose.rotation);

		return {{relative_translation.x, relative_translation.y}, relative_rotation};
	}

	Vector field_to_robot(const Pose2d &pose, const Vector &vector) {
		return vector::rotateBy(vector, rotation2d::inverse(pose.rotation));
	}

	Vector robot_to_field(const Pose2d &pose, const Vector &vector) {
		return vector::rotateBy(vector, pose.rotation);
	}
}
