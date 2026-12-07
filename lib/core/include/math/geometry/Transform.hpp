#pragma once

#include "Translation.hpp"
#include "Rotation.hpp"
#include "Twist.hpp"

namespace core {
    class Pose;
    class Transform {
        private:
            Translation translation;
            Rotation rotation;
        public:
            constexpr Transform() = default;
            constexpr Transform( const Translation& translation, const Rotation& rotation) : translation(translation), rotation(rotation) {}
            constexpr Transform(double x, double y, const Rotation& rotation) : translation(x, y), rotation(rotation) {}

            Transform(const Pose& initial, const Pose& final);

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

            Transform operator+(const Transform& other) const {
                return {
                    translation + other.translation.rotate_by(rotation),
                    rotation + other.rotation
                };
            }

            Transform inverse() const {
                const Rotation inverse_rotation = -rotation;

                return {(-translation).rotate_by(inverse_rotation), inverse_rotation};
            }

            Transform operator-() const {
                return inverse();
            }

            Transform operator-(const Transform& other) const {
                return *this + -other;
            }

            Transform operator*(double scalar) const {
                return {translation * scalar, rotation * scalar};
            }

            Transform operator/(double scalar) const {
                return *this * (1.0 / scalar);
            }

            constexpr bool operator==(const Transform& other) const {
                return translation == other.translation && rotation == other.rotation;
            }

            bool is_near(const Transform& other, double linear_tolerance = 1e-6, double angular_tolerance = 1e-6) const {
                return translation.is_near(other.translation, linear_tolerance) && rotation.is_near(other.rotation, angular_tolerance);
            }

            Twist log() const;
    };
}
