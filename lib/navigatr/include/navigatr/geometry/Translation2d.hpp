#pragma once

#include "Vector.hpp"
#include "Rotation2d.hpp"

namespace navigatr {
	struct Translation2d {
		double x = 0.0;
		double y = 0.0;
	};

	namespace translation2d {
		double distance(const Translation2d &a, const Translation2d &b);
	
		Vector to_vector(const Translation2d &translation);
		Vector displacement(const Translation2d &start, const Translation2d &end);

		Rotation2d angle_to(const Translation2d &start, const Translation2d &end);

		Translation2d translate(const Translation2d &translation, const Vector &vector);
		Translation2d interpolate(const Translation2d &start, const Translation2d &end, double t);
	};
}
