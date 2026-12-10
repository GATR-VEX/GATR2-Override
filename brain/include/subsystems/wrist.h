#pragma once
#include "api.h"


void manualWristControl();

namespace wrist {
	extern pros::MotorGroup wristMotors;

	void set_position(double position, int speed);
	void set_position_relative(double position);
	void initialize();
	void periodic(); //Runs Periodically
    extern int wristPosition;
    extern double wristAdjustment;

}
