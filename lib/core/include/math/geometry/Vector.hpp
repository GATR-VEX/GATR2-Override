#pragma once

#include <cmath>
#include <optional>

#include "Rotation.hpp"

namespace core {
	class Vector {
		private:
			double x = 0.0;
			double y = 0.0;
		public:
			constexpr Vector() = default;
			constexpr Vector(double x, double y): x(x), y(y) {}
			
			constexpr double get_x() const {
				return x;
			};

			constexpr double get_y() const {
				return y;
			};
			
			constexpr Vector operator+(const Vector& other) const {
				return {x + other.x, y + other.y};
			}

			constexpr Vector operator-() const {
				return {-x, -y};
			}

			constexpr Vector operator-(const Vector& other) const {
				return *this + -other;
			}

			constexpr Vector operator*(double scalar) const {
				return {x * scalar, y * scalar};
			}

			constexpr bool operator==(const Vector& other) const {
				return x == other.x && y == other.y;
			}

			bool is_near(const Vector& other, double tolerance = 1e-6) const {
				return (*this - other).norm() <= tolerance;
			}

			constexpr double dot(const Vector& other) const {
				return x * other.x + y * other.y;
			}

			constexpr double cross(const Vector& other) const {
				return x * other.y - y * other.x;
			}

			constexpr double norm_squared() const {
				return dot(*this);
			}

			double norm() const {
				return std::hypot(x, y);
			}

			Vector normalized() const {
				const double length = norm();

				if (length <= 1e-6) {
					return {};
				}

				return *this * (1.0 / length); // consider benefits of overloading the / operator
			}

			Vector projection(const Vector &onto) const {
				const double length_squared = onto.norm_squared();

				if (length_squared <= 1e-12) {
					return {};
				}

				return onto * (dot(onto) / length_squared);
			}

			std::optional<Rotation> direction() const {
				if (norm() <= 1e-6) {
					return std::nullopt;
				}

				return Rotation(x, y);
			}

			constexpr Vector rotate_by(const Rotation& rotation) const {
				return {
					x * rotation.cos() - y * rotation.sin(),
					x * rotation.sin() + y * rotation.cos()
				};
			}
	};
}
