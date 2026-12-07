#include <cmath>

#include "../../../include/math/geometry/Transform.hpp"
#include "../../../include/math/geometry/Pose.hpp"

namespace core {
	namespace {
		void coefficients(double theta, double& s, double& c) {
			if (std::abs(theta) < 1e-6) {
				s = 1.0 - theta * theta / 6.0;
				c = theta / 2.0;
			} else {
				s = std::sin(theta) / theta;
				const double half_sine = std::sin(theta / 2.0);
				c = 2.0 * half_sine * half_sine / theta;
			}
		}
	}

	Transform::Transform(const Pose& initial, const Pose& final): translation((final.get_translation() - initial.get_translation()).rotate_by(-initial.get_rotation())), rotation(final.get_rotation() - initial.get_rotation()) {}
	Transform Twist::exp() const {
		double s;
		double c;

		coefficients(dtheta, s, c);

		return {
			dx * s - dy * c,
			dx * c + dy * s,
			Rotation(dtheta)
		};
	}

	Twist Transform::log() const {
		const double theta = rotation.radians();
		double s;
		double c;

		coefficients(theta, s, c);

		const double determinant = s * s + c * c;
		const double x = translation.get_x();
		const double y = translation.get_y();

		return {
			(s * x + c * y) / determinant,
			(-c * x + s * y) / determinant,
			theta
		};
	}
}
