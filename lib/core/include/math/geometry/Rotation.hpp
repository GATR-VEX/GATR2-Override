#pragma once

#include <algorithm>
#include <iostream>
#include <cmath>
#include <numbers>

namespace core {
	class Rotation {
		private:
			double cosine = 1.0;
			double sine = 0.0;

			static constexpr double PI = std::numbers::pi_v<double>;
		public:
			constexpr Rotation() = default;
			explicit Rotation(double radians): cosine(std::cos(radians)), sine(std::sin(radians)) {};
			Rotation(double x, double y) {
				double magnitude = std::hypot(x, y);

				if (magnitude > 1e-6) {
					cosine = x / magnitude;
					sine = y / magnitude;
				} else {
					std::cout << "X and Y components of Rotation2d are zero, using default values instead" << std::endl;	
				}
			}

			static Rotation from_radians(double radians) {
				return Rotation(radians);
			}

			static Rotation from_degrees(double degrees) {
				return Rotation(degrees * PI / 180.0);
			}

			static Rotation from_rotations(double rotations) {
				return Rotation(rotations * 2.0 * PI);
			}

			constexpr double cos() const {
				return cosine;
			}

			constexpr double sin() const {
				return sine;
			}

			constexpr double tan() const {
				return sin() / cos();
			}

			double radians() const {
				return std::atan2(sine, cosine);
			}

			double degrees() const {
				return radians() * 180.0 / PI;
			}

			double rotations() const {
				return radians() / (2.0 * PI);
			}

			Rotation operator+(const Rotation& other) const {
				return rotate_by(other);
			}

			Rotation operator-() const {
				return {cosine, -sine};
			}

			Rotation operator-(const Rotation& other) const {
				return *this + -other;
			}

			Rotation operator*(double scalar) const {
				return Rotation(radians() * scalar);	
			}

			Rotation operator/(double scalar) const {
				return *this * (1.0 / scalar);
			}

			constexpr bool operator==(const Rotation& other) const {
				return cosine == other.cosine && sine == other.sine;
			}

			bool is_near(const Rotation& other, double tolerance = 1e-6) const {
				return std::abs((*this - other).radians()) <= tolerance;
			}

			Rotation rotate_by(const Rotation& other) const {
				return {
					cos() * other.cos() - sin() * other.sin(),
					cos() * other.sin() + sin() * other.cos()
				};
			}

			Rotation relative_to(const Rotation& other) const {
				return rotate_by(-other);
			}

			Rotation interpolate(const Rotation& end, double t) const {
				return *this + (end - *this) * std::clamp(t, 0.0, 1.0);
			}
	};	
}
