#pragma once

namespace controller {
	class ArmFeedforward {
		public:
			ArmFeedforward(double ks, double kv, double kg, double ka = 0.0, double period = 0.01);

			double calculate(double angle, double velocity, double acceleration) const;
			double calculate(double angle, double velocity) const;
			double calculateWithVelocities(double angle, double current_velocity, double next_velocity) const;

			void setCoefficients(double ks, double kv, double kg, double ka = 0.0, double period = 0.01);

			double getKS() const;
			double getKV() const;
			double getKG() const;
			double getKA() const;
			double getPeriod() const;
		private:
			double ks;
			double kv;
			double kg;
			double ka;
			double period;
	};
}
