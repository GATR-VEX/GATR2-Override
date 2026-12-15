#pragma once

#include <cmath>

namespace core {
	class Transform;
	class Twist {
		private:
			double dx = 0.0;
			double dy = 0.0;
			double dtheta = 0.0;
		public:
			constexpr Twist() = default;
			constexpr Twist(double dx, double dy, double dtheta): dx(dx), dy(dy), dtheta(dtheta) {}

			constexpr double get_dx() const {
				return dx;
			}

			constexpr double get_dy() const {
				return dy;
			}

			constexpr double get_dtheta() const {
				return dtheta;
			}

			constexpr Twist operator+(const Twist& other) const {
				return {
					dx + other.dx,
					dy + other.dy,
					dtheta + other.dtheta
				};
			}

			constexpr Twist operator-() const {
				return {-dx, -dy, -dtheta};
			}

			constexpr Twist operator-(const Twist& other) const {
				return *this + -other;
			}

			constexpr Twist operator*(double scalar) const {
				return {
					dx * scalar,
					dy * scalar,
					dtheta * scalar
				};
			}

			constexpr Twist operator/(double scalar) const {
				return *this * (1.0 / scalar);
			}

			constexpr bool operator==(const Twist& other) const {
				return dx == other.dx && dy == other.dy && dtheta == other.dtheta;
			}

			bool is_near(const Twist &other, double linear_tolerance = 1e-6, double angular_tolerance = 1e-6) const {
				return std::hypot(dx - other.dx, dy - other.dy) <= linear_tolerance && std::abs(dtheta - other.dtheta) <= angular_tolerance;
			}

			Transform exp() const;
	};
}
