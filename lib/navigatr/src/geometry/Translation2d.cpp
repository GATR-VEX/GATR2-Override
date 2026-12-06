#include "navigatr/geometry/Translation2d.hpp"

#include <algorithm>

namespace navigatr::translation2d {
	double distance(const Translation2d &a, const Translation2d &b) {
		return vector::magnitude(displacement(a, b));
	}

	Vector to_vector(const Translation2d &translation) {
		return {translation.x, translation.y};
	}

	Vector displacement(const Translation2d &start, const Translation2d &end) {
		return {end.x - start.x, end.y - start.y};
	}

	Rotation2d angle_to(const Translation2d &start, const Translation2d &end) {
		return vector::direction(displacement(start, end));
	}

	Translation2d translate(const Translation2d &translation, const Vector &vector) {
		return {
			translation.x + vector.x,
			translation.y + vector.y
		};
	}

	Translation2d interpolate(const Translation2d &start, const Translation2d &end, double t) {
		t = std::clamp(t, 0.0, 1.0);
		const Vector delta = displacement(start, end);

		return translate(start, vector::scale(delta, t));
	}
}
