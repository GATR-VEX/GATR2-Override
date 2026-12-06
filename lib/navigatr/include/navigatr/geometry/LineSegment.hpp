#pragma once

#include "Vector.hpp"
#include "Translation2d.hpp"

namespace navigatr {
	struct LineSegment {
		Translation2d start;
		Translation2d end;
	};

	namespace line_segment {
		double length(const LineSegment &line_segment);
		double projection_fraction(const LineSegment &line_Segment, const Translation2d &position);
		double cross_track_error(const LineSegment &line_Segment, const Translation2d &position);

		Vector direction(const LineSegment &line_Segment);

		Translation2d interpolate(const LineSegment &line_segment, double t);
		Translation2d closest_point(const LineSegment &line_segment, const Translation2d &position);
	}
}
