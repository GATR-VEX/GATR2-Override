#pragma once
#include "api.h"


void manualWristControl();

namespace wrist {
	extern pros::Motor wrist1;
    extern pros::Motor wrist2;

	void set_position(double position, int speed);
	void set_position_relative(double position);
    void validateConnection();
	void initialize();
	void periodic(); //Runs Periodically
    bool softResetCheck(double now, double preivous);
    extern int wristPosition;
    extern double wristAdjustment;
    extern double motor1Lag;
    extern double motor2Lag;

}
