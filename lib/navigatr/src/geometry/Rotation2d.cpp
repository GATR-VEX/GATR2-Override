#include "navigatr/geometry/Rotation2d.hpp"

#include <cmath>
#include <algorithm>

namespace navigatr::rotation2d {
	double cosine(const Rotation2d &rotation) {
		return std::cos(rotation.radians);
	}

	double sine(const Rotation2d &rotation) {
		return std::sin(rotation.radians);
	}

	Rotation2d from_degrees(double degrees) {
		return {degrees * PI / 180.0};
	}

	double to_degrees(const Rotation2d &rotation) {
		return rotation.radians * 180 / PI;
	}

	Rotation2d normalize(const Rotation2d &rotation) {
		return {std::remainder(rotation.radians, 2 * PI)};
	}

	Rotation2d inverse(const Rotation2d &rotation) {
		return {-rotation.radians};
	}

	Rotation2d add(const Rotation2d &a, const Rotation2d &b) {
		return {a.radians + b.radians};
	}

	Rotation2d subtract(const Rotation2d &a, const Rotation2d &b) {
		return {a.radians - b.radians};
	}

	Rotation2d difference(const Rotation2d &current, const Rotation2d &target) {
		return normalize(subtract(target, current));
	}

	Rotation2d interpolate(const Rotation2d &start, const Rotation2d &end, double t) {
		t = std::clamp(t, 0.0, 1.0);
		const Rotation2d delta = difference(start, end);

		return {start.radians + delta.radians * t};
	}
}
