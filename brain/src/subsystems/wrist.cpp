#include "subsystems/wrist.h"
#include "main.h"


pros::MotorGroup wristMotors(
    {-19, 13}, //13 is Temporary, if having issues you should probably change it back to 20
    pros::v5::MotorGears::red,
    pros::v5::MotorUnits::degrees
);


int setPoint_Wrist = 0;
bool isHeld = false;
int holdPosition = 0;


void manualWristControl()
{
    if ((master.get_digital(pros::E_CONTROLLER_DIGITAL_A)))
    {
        wristMotors.move(60);
        isHeld = true;
    }
    else if ((master.get_digital(pros::E_CONTROLLER_DIGITAL_B)))
    {
        wristMotors.move(-60);
        isHeld=true;
    }
    else{
    if (isHeld)
    {
        holdPosition = wristMotors.get_position();
        isHeld=false;
    }
        wristMotors.move_absolute(holdPosition, 60);
    }
}
    