#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include <optional>

#include "Rotation.hpp"
#include "Vector.hpp"

namespace core {
	class Translation {
		private:
			double x = 0.0;
			double y = 0.0;
		public:
			constexpr Translation() = default;
			constexpr Translation(double x, double y): x(x), y(y) {}
			constexpr Translation(double distance, const Rotation& rotation): x(distance * rotation.cos()), y(distance * rotation.sin()) {}

			constexpr double get_x() const {
				return x;
			}

			constexpr double get_y() const {
				return y;
			}

			constexpr Translation operator+(const Translation& other) const {
				return {x + other.x, y + other.y};
			}

			constexpr Translation operator-() const {
				return {-x, -y};
			}

			constexpr Translation operator-(const Translation& other) const {
				return *this + -other;
			}

			constexpr Translation operator*(double scalar) const {
				return {x * scalar, y * scalar};
			}

			constexpr Translation operator/(double scalar) const {
				return *this * (1.0 / scalar);
			}

			constexpr bool operator==(const Translation& other) const {
				return x == other.x && y == other.y;
			}

			bool is_near(const Translation& other, double tolerance = 1e-6) const {
				return distance(other) <= tolerance;
			}

			constexpr Vector to_vector() const {
				return Vector(x, y);
			}

			constexpr Vector displacement_to(const Translation& other) const {
				return (other - *this).to_vector();
			}

			double norm() const {
				return std::hypot(x, y);
			}

			constexpr double norm_squared() const {
				return x * x + y * y;
			}

			double distance(const Translation& other) const {
				return (*this - other).norm();
			}

			constexpr double distance_squared(const Translation& other) const {
				return (*this - other).norm_squared();
			}

			std::optional<Rotation> angle() const {
				return to_vector().direction();
			}

			std::optional<Rotation> angle_to(const Translation& other) const {
				return displacement_to(other).direction();
			}

			constexpr Translation rotate_by(const Rotation& rotation) const {
				const Vector resultant = to_vector().rotate_by(rotation);
				return {resultant.get_x(), resultant.get_y()};
			}

			constexpr Translation rotate_around(const Translation& center, const Rotation& rotation) const {
				return center + (*this - center).rotate_by(rotation);
			}

			constexpr Translation interpolate(const Translation &other, double t) const {
				return *this + (other - *this) * std::clamp(t, 0.0, 1.0);
			}

			Translation nearest(const std::vector<Translation>& translations) const {
				if (translations.empty()) {
					return *this;
				}

				Translation closest = translations.front();
				double minimum = distance_squared(closest);

				for (const Translation& candidate : translations) {
					const double distance = distance_squared(candidate);

					if (distance < minimum) {
						closest = candidate;
						minimum = distance;
					}
				}

				return closest;
			}
	};
}
