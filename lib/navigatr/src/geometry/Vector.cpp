#include "navigatr/geometry/Vector.hpp"

#include <cmath>

namespace navigatr::vector {
	double magnitude(const Vector &vector) {
		return std::hypot(vector.x, vector.y);
	}

	double dot(const Vector &a, const Vector &b) {
		return a.x * b.x + a.y *b.y;
	}

	double cross(const Vector &a, const Vector &b) {
		return a.x * b.y - a.y * b.x;
	}

	Vector add(const Vector &a, const Vector &b) {
		return {a.x + b.x, a.y + b.y};
	}

	Vector subtract(const Vector &a, const Vector &b) {
		return {a.x - b.x, a.y - b.y};
	}

	Vector scale(const Vector &vector, double scaler) {
		return {vector.x * scaler, vector.y * scaler};
	}

	Vector normalize(const Vector &vector) {
		const double length = magnitude(vector);

		if (length < 1e-9) {
			return {0.0, 0.0};
		}

		return {
			vector.x / length,
			vector.y / length
		};
	}

	Vector projection(const Vector &a, const Vector &b) {
		const double squared_length = dot(b, b);

		if (squared_length < 1e-18) {
			return {0.0, 0.0};
		}

		const double scaler = dot(a, b) / squared_length;

		return scale(b, scaler);
	}

	Vector rotateBy(const Vector &vector, const Rotation2d &rotation) {
		const double cosine = std::cos(rotation.radians);
		const double sine = std::sin(rotation.radians);

		return {
			vector.x * cosine - vector.y * sine,
			vector.x * sine + vector.y * cosine
		};
	}

	Rotation2d direction(const Vector &vector) {
		if (magnitude(vector) < 1e-9) {
			return {0.0};
		}

		return {std::atan2(vector.y, vector.x)};
	}
}
