#pragma once

#include "api.h"

void mecanumArcadeDrive();
void tankNormalDrive();

//Definitions 
extern pros::MotorGroup frontRight;
extern pros::MotorGroup frontLeft;
extern pros::MotorGroup backRight;
extern pros::MotorGroup backLeft;

//Variables for Mecanum Joystick Math
extern int forward;
extern int sideways;
extern int rotate;

//Variables for Tank Math
extern int leftStick;
extern int rightStick;

