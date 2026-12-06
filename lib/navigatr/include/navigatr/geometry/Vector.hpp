#pragma once

#include "Rotation2d.hpp"

namespace navigatr {
	struct Vector {
		double x = 0.0;
		double y = 0.0;
	};
	
	namespace vector {
		double magnitude(const Vector &vector);

		double dot(const Vector &a, const Vector &b);
		double cross(const Vector &a, const Vector &b);

		Vector add(const Vector &a, const Vector &b);
		Vector subtract(const Vector &a, const Vector &b);

		Vector scale(const Vector &vector, double scaler);
		Vector normalize(const Vector &vector);
		Vector projection(const Vector &a, const Vector &b);

		Vector rotateBy(const Vector &vector, const Rotation2d &rotation);

		Rotation2d direction(const Vector &vector);
	}
}
