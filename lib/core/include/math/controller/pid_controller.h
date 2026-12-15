#include <limits>

class PIDController {
	private:
		double kp;
		double ki;
		double kd;
		double period;

		double integral = 0.0;
		double minimum_integral = -1e6;
		double maximum_integral = 1e6;
		double izone = std::numeric_limits<double>::infinity();

		double previous_measurement = 0.0;
		bool has_previous_measurement = false;

		double error = 0.0;
		double error_derivative = 0.0;

		double position_tolerance = 0.05;
		double velocity_tolerance = std::numeric_limits<double>::infinity();
	public:
		PIDController(double kp, double ki, double kd, double period = 0.01);
		PIDController(double kp, double kd, double period = 0.01);

		double calculate(double measurement, double setpoint);
		void reset();

		void setPID(double kp, double ki, double kd);
		void setIZone(double izone);
		void getIntegralRange(double minimum, double maximum);
		void setTolerance(double position, double velocity);

		double getKP() const;
		double getKI() const;
		double getKD() const;
		double getPeriod() const;
		double getPositionTolerance() const;
		double getVelocityTolerance() const;
};
