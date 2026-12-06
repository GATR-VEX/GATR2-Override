#include "navigatr/geometry/LineSegment.hpp"

namespace navigatr::line_segment {
	double length(const LineSegment &line_segment) {
		return translation2d::distance(line_segment.start, line_segment.end);
	}

	double projection_fraction(const LineSegment &line_segment, const Translation2d &position) {
		const Vector ab = translation2d::displacement(line_segment.start, line_segment.end);
		const Vector ap = translation2d::displacement(line_segment.start, position);

		double squared_length = vector::dot(ab, ab);

		if (squared_length < 1e-18) {
			return 0.0;
		}

		return vector::dot(ap, ab) / squared_length;
	}

	double cross_track_error(const LineSegment &line_segment, const Translation2d &position) {
		const Vector unit_direction = direction(line_segment);
		const Vector ap = translation2d::displacement(line_segment.start, position);

		return vector::cross(unit_direction, ap);
	}

	Vector direction(const LineSegment &line_segment) {
		const Vector displacement = translation2d::displacement(line_segment.start, line_segment.end);

		return vector::normalize(displacement);
	}

	Translation2d interpolate(const LineSegment &line_segment, double t) {
		return translation2d::interpolate(line_segment.start, line_segment.end, t);
	}

	Translation2d closest_point(const LineSegment &line_segment, const Translation2d &position) {
		const double t = projection_fraction(line_segment, position);

		return interpolate(line_segment, t);
	}
}
