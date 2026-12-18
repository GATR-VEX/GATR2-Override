#pragma once 

#include <numbers>

namespace positions {
	static constexpr double PI = std::numbers::pi_v<double>;

	namespace elevator {
		static constexpr double RETRACTED = 0.25;
		static constexpr double PIN_SCORING_HEIGHT = 2.5;
		static constexpr double STAGING_BEFORE_COLLIDE = 5;
	}

	namespace arm {
		static constexpr double STOWED = -2.18166; // 125 degrees
		static constexpr double HIGH_SCORING_POSITION = PI / 3;
		static constexpr double MATCHLOADER = -PI / 3.3;
		static constexpr double LOW_SCORING_POSITION = -PI / 4;
	}

	namespace manipulator {
		static constexpr double STOWED = 0.53281411404; // 30.5 degrees
		static constexpr double SCORE_HIGH = -PI / 2;
		static constexpr double MATCHLOADER = PI / 3;
		static constexpr double SCORE_LOW = 0;
	}
}
