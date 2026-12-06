#pragma once

namespace navigatr {
	struct Rotation2d {
		double radians = 0.0;
	};

	namespace rotation2d {
		inline constexpr double PI = 3.141592653589;

		double cosine(const Rotation2d &rotation);
		double sine(const Rotation2d &rotation);

		Rotation2d from_degrees(double degrees);
		double to_degrees(const Rotation2d &rotation);

		Rotation2d normalize(const Rotation2d &rotation);
		Rotation2d inverse(const Rotation2d &rotation);

		Rotation2d add(const Rotation2d &a, const Rotation2d &b);
		Rotation2d subtract(const Rotation2d &a, const Rotation2d &b);
		Rotation2d difference(const Rotation2d &current, const Rotation2d &target);
		Rotation2d interpolate(const Rotation2d &start, const Rotation2d &end, double t);
	}	
}
