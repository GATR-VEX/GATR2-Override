#pragma once

#include <vector>

#include "commands/subsystem.h"
#include "pros/motor_group.hpp"

class Arm: public Subsystem {
	private:
		pros::MotorGroup motors;

		double current_position = 0.0;
		double target_position = 0.0;
		double current_velocity = 0.0;
		double current = 0.0;
		double temperature = 0.0;

		void setVoltage(double volts);

		double getRawPosition(std::vector<double> positions);
		double getRawVelocity(std::vector<double> velocities);
	public:
		Arm();

		void periodic() override;
		void periodicAfterScheduler() override;

		double getPosition() const;
		double getVelocity() const;

		bool atTargetPosition() const;

		CommandPtr zero();
		CommandPtr stow();
		CommandPtr runToPosition(double radians);
};
