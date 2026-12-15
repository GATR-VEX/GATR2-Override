#pragma once

namespace controller {
	class SimpleMotorFeedforward {
		public:
			SimpleMotorFeedforward(double ks, double kv, double ka = 0.0, double period = 0.01);

			double calculate(double velocity) const;
			double calulcateWithVelocities(double current_velocity, double next_velocity) const;

			void setCoefficients(double ks, double kv, double ka = 0.0);

			double getKS() const;
			double getKV() const;
			double getKA() const;
			double getPeriod() const;
		private:
			double ks;
			double kv;
			double ka;
			double period;
	};
}
