#pragma once
#include "api.h"

extern pros::Motor endEffectorSpin;
extern pros::Motor endEffectorScore;
extern int spinFlipValue;
extern int spinFlipOffest;
extern int flipExcess;

void manualEndEffectorControl();
void autoSpinLevel();