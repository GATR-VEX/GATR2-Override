#include "subsystems/wrist.h"
#include "main.h"


pros::MotorGroup wristMotors({-19,20});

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
    