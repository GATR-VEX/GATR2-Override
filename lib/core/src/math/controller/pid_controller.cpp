#include <algorithm>
#include <cmath>

#include "math/controller/pid_controller.h"

PIDController::PIDController(double kp, double ki, double kd) {
	if (kp < 0.0 || ki < 0.0 || kd < 0.0) {
		throw "Coefficients for PID controller must be an unsigned number";
	}
}

double PIDController::calculate(double measurement, double setpoint, double period) {
	if (!std::isfinite(measurement) || !std::isfinite(setpoint) || !std::isfinite(period) || period <= 0) {
		reset();
		return 0.0;
	}

	error = setpoint - measurement;
	error_derivative = 0.0;

	if (has_previous_measurement) {
		error_derivative = -(measurement - previous_measurement) / period;
	}

	previous_measurement = measurement;
	has_previous_measurement = true;

	if (std::abs(error) > izone) {
		integral = 0.0;
	} else if (ki != 0) {
		integral += error * period;
		integral = std::clamp(integral, minimum_integral / ki, maximum_integral / ki);
	}

	return kp * error + ki * integral + kd * error_derivative;
}

void PIDController::reset() {
	integral = 0.0;
	error = 0.0;
	error_derivative = 0.0;
	previous_measurement = 0.0;
	has_previous_measurement = false;
}

void PIDController::setPID(double kp, double ki, double kd) {
	this->kp = kp;
	this->ki = ki;
	this->kd = kd;
}

void PIDController::setIZone(double izone) {
	this->izone = izone;
}

void PIDController::setIntegralRange(double minimum, double maximum) {
	this->minimum_integral = minimum;
	this->maximum_integral = maximum;
}

void PIDController::setTolerance(double position, double velocity) {
	this->position_tolerance = position;
	this->velocity_tolerance = velocity;
}

double PIDController::getKP() const {
	return this->kp;
}

double PIDController::getKI() const {
	return this->ki;
}

double PIDController::getKD() const {
	return this->kd;
}

double PIDController::getPeriod() const {
	return this->period;
}

double PIDController::getPositionTolerance() const {
	return this->position_tolerance;
}

double PIDController::getVelocityTolerance() const {
	return this->velocity_tolerance;
}
