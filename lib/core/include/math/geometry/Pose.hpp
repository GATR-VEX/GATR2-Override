#pragma once

#include <cmath>
#include <vector>

#include "Transform.hpp"

namespace core {
	class Pose {
		private:
			Translation translation;
			Rotation rotation;
		public:
			constexpr Pose() = default;
			constexpr Pose(const Translation& translation, const Rotation& rotation): translation(translation), rotation(rotation) {}
			constexpr Pose(double x, double y, const Rotation& rotation): translation(x, y), rotation(rotation) {}

			constexpr Translation get_translation() const {
				return translation;
			}

			constexpr Rotation get_rotation() const {
				return rotation;
			}

			constexpr double get_x() const {
				return translation.get_x();
			}

			constexpr double get_y() const {
				return translation.get_y();
			}

			Pose operator+(const Transform& transform) const {
                return transform_by(transform);
            }

            Transform operator-(const Pose& reference) const {
                return Transform(reference, *this);
            }

            Pose operator*(double scalar) const {
                return {translation * scalar, rotation * scalar};
            }

            Pose operator/(double scalar) const {
                return *this * (1.0 / scalar);
            }

            constexpr bool operator==(const Pose& other) const {
                return translation == other.translation && rotation == other.rotation;
			}

            bool is_near(const Pose& other, double linear_tolerance = 1e-6, double angular_tolerance = 1e-6) const {
                return translation.is_near(other.translation, linear_tolerance) && rotation.is_near(other.rotation, angular_tolerance);
            }

            double distance(const Pose& other) const {
                return translation.distance(other.translation);
            }

            Pose transform_by(const Transform& transform) const {
                return {
                    translation + transform.get_translation().rotate_by(rotation),
                    rotation + transform.get_rotation()
                };
            }

            Pose relative_to(const Pose& reference) const {
                const Transform relative = *this - reference;

                return {
                    relative.get_translation(),
                    relative.get_rotation()
                };
            }

            Pose rotate_by(const Rotation& angle) const {
                return {
					translation.rotate_by(angle),
                    rotation + angle
                };
            }

            Pose rotate_around(const Translation& center, const Rotation& angle) const {
                return {
                    translation.rotate_around(center, angle),
                    rotation + angle
                };
            }

            Vector field_to_robot(const Vector& vector) const {
                return vector.rotate_by(-rotation);
            }

            constexpr Vector robot_to_field(const Vector& vector) const {
                return vector.rotate_by(rotation);
            }

            Pose exp(const Twist& twist) const {
                return *this + twist.exp();
            }

            Twist log(const Pose& end) const {
                return (end - *this).log();
            }

            Pose interpolate(const Pose& end, double t) const {
                if (t <= 0.0) return *this;
                if (t >= 1.0) return end;

                return exp(log(end) * t);
            }

            Pose nearest(const std::vector<Pose>& poses) const {
                if (poses.empty()) {
                    return *this;
                }

                Pose closest = poses.front();
                double minimum = translation.distance_squared(closest.translation);

                for (const Pose& candidate : poses) {
                    const double distance = translation.distance_squared(candidate.translation);

                    if (distance < minimum || (distance == minimum && std::abs((candidate.rotation - rotation).radians()) < std::abs((closest.rotation - rotation).radians()))) {
                        closest = candidate;
                        minimum = distance;
                    }
                }

                return closest;
            }

	};
}
