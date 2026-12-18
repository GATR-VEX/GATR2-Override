#pragma once

#include <vector>

#include "commands/subsystem.h"
#include "pros/motor_group.hpp"

class Elevator: public Subsystem {
	private:
		pros::MotorGroup motors;

		double current_position = 0.0;
		double target_position = 0.0;
		double current_velocity = 0.0;
		double current = 0.0;
		double temperature = 0.0;

		bool at_target_position = false;
		bool zeroed = true;

		void setVoltage(double volts);

		double getRawPosition(std::vector<double> positions);
		double getRawVelocity(std::vector<double> velocities);
		double getRawCurrent();
		double getRawTemperature();
	public:
		Elevator();

		void periodic() override;
		void periodicAfterScheduler() override;

		double getPosition();
		double getVelocity();

		bool atTargetPosition() const;

		CommandPtr zero();
		CommandPtr stow();
		CommandPtr manual(std::function<bool()> raise, std::function<bool()> lower);
		CommandPtr runToPosition(double position);
};

