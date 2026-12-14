#pragma once
#include "api.h"


extern int spinFlipValue;
extern int spinFlipOffest;
extern int flipExcess;

void manualEndEffectorControl();
void autoSpinLevel();

namespace endEff {
    extern pros::Motor endEffectorSpin;
    extern pros::Motor endEffectorScore;
    extern double spinAdjustment;
    void set_position_spin(double position, int RPM);
	void set_position_relative_spin(double position, int RPM);
    void set_score_speed(int speed);
	void initialize();
	void periodic(); //Runs Periodically
}