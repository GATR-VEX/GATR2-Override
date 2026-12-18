#pragma once

#include <vector>

#include "commands/subsystem.h"
#include "pros/motors.hpp"

class Wrist: public Subsystem {
	private:
		pros::Motor motor;

		double current_position = 0.0;
		double target_position = 0.0;
		double current_velocity = 0.0;
		double current = 0.0;
		double temperature = 0.0;

		void setVoltage(double volts);

		double getRawPosition(std::vector<double> positions);
		double getRawVelocity(std::vector<double> velocities);
	public:
		Wrist();

		void periodic() override;
		void periodicAfterScheduler() override;

		double getPosition() const;
		double getVelocity() const;

		CommandPtr runToPosition(double radians);
};

