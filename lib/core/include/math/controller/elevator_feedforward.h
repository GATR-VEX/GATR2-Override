#pragma once

namespace controller {
	class ElevatorFeedforward {
		public:
			ElevatorFeedforward(double ks, double kv, double kg, double ka = 0.0, double period = 0.01);

			double calculate(double velocity) const;
			double calculateWithVelocities(double current_velocities, double next_velocity) const;

			void setCoefficients(double ks, double kv, double kg, double ka = 0.0);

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
