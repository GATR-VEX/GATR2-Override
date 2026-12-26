#pragma once

#include <numbers>
#include <cmath>
#include <vector>

namespace core {
	template<typename T>
	bool average_finite(const std::vector<T>& values, double& result) {
		double sum = 0.0;
		int count = 0;

		for (const T value: values) {
			if (std::isfinite(static_cast<double>(value))) {
				sum += static_cast<double>(value);
				++count;
			}
		}

		if (count == 0) return false;
		result = sum / count;

		return true;
	}

	inline double wrap_angle(double radians) {
    	constexpr double PI = std::numbers::pi_v<double>;

    	double wrapped = std::fmod(radians + PI, 2.0 * PI);

    	if (wrapped < 0.0) {
        	wrapped += 2.0 * PI;
    	}

    	return wrapped - PI;
	}
}
