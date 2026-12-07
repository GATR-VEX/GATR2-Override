#include "subsystems/endEffector.h"
#include "main.h"

pros::Motor endEffectorScore({17});
pros::Motor endEffectorSpin({18});

int endHoldPosition = 0;
int endIsHeld = false;


void manualEndEffectorControl()
{
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1))
    {
        endEffectorScore.move(127);
    }
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
    {
        endEffectorScore.move(-127);
    }
    else
    {
        endEffectorScore.move(0);
    }

     if ((master.get_digital(pros::E_CONTROLLER_DIGITAL_X)))
    {
        endEffectorSpin.move(60);
        endIsHeld = true;
    }
    else{
    if (endIsHeld)
    {
        endHoldPosition = endEffectorSpin.get_position();
        endIsHeld=false;
    }
        endEffectorSpin.move_absolute(endHoldPosition, 60);
    }
}