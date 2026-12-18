#pragma once

#include "commands/subsystem.h"
#include "pros/motors.hpp"

class Manipulator: public Subsystem {
	private:
		pros::Motor pivot;
		pros::Motor roller;

		double pivot_current_position = 0.0;
		double pivot_target_position = 0.0;

		double pivot_current_velocity = 0.0;
		double roller_current_velocity = 0.0;

		double pivot_current = 0.0;
		double roller_current = 0.0;

		double pivot_temperature = 0.0;
		double roller_temperature = 0.0;

		bool pivot_ready = false;
        bool pivot_target_dirty = true;
        bool roller_ready = false;

		void setPivotVoltage(double volts);
		void setRollerVoltage(double volts);

		void setTargetPosition(double radians);
	public:
		Manipulator();

		enum class PivotDirection {
			COUNTERCLOCKWISE,
			CLOCKWISE
		};

		void periodic() override;
		void periodicAfterScheduler() override;

		double getPivotPosition() const;
		double getPivotPositionContinuous() const;
		double getPivotVelocity() const;

		double getRollerVelocity() const;

		bool atTargetPosition() const;
		int getRollerDirection() const;

		CommandPtr runPivotToPosition(double radians);
		CommandPtr runRollerVoltage(double volts);
};

