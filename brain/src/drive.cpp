#include "api.h"
#include "drive.h"
#include "main.h"
//3 left lift back, 8 left lift front

pros::MotorGroup frontRight({10,-6});
pros::MotorGroup frontLeft({5,-9});
pros::MotorGroup backRight({-2,7});
pros::MotorGroup backLeft({1,-4});


void mecanumArcadeDrive()
{
    int forward = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    int sideways = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
    int rotate = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);

    frontRight.move(forward-sideways-rotate);
    frontLeft.move(forward+sideways+rotate);
    backRight.move(forward+sideways-rotate);
    backLeft.move(forward-sideways+rotate);
}

void tankNormalDrive()
{
    leftStick = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    rightStick = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

    frontRight.move(rightStick);
    frontLeft.move(rightStick);
    backRight.move(leftStick);
    backLeft.move(leftStick);
}