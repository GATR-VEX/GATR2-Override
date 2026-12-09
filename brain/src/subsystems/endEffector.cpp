#include "subsystems/endEffector.h"
#include "main.h"
#include "subsystems/wrist.h"

pros::Motor endEffectorScore(17,
    pros::v5::MotorGears::green,
    pros::v5::MotorUnits::degrees);
    
pros::Motor endEffectorSpin(
    18,
    pros::v5::MotorGears::green,
    pros::v5::MotorUnits::degrees
);

int endHoldPosition = 0;
int endIsHeld = false;
int spinFlipValue = 225; //Mathematically Correct Degrees To Spin Motor for a 180 Flip of End Effector
int spinFlipOffest = 0; //Offset for Mechanical Reasons, Number Can be Adjusted, determined from Trial and Error
int previousValue = 1000; //Just Needs to Be Far From 0 Originally
int flipExcess = 0;

void manualEndEffectorControl()
{
    
    //Manual Control of Scoring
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
        
    //Flips End Effector 180, It Also Changes flipExcess to Allow Macros to Account for This Change
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP))
    {
        endEffectorSpin.move_relative(spinFlipValue+spinFlipOffest, 100);
        flipExcess = flipExcess + spinFlipValue + spinFlipOffest;
    }




    
    //Manual Control in One Direction of Spinning the End Effector
    /*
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
        */
        
    
}

/* Attempt at Keeping the End Effecter Parallel to the Ground In Real Time
void autoSpinLevel(){
    int wristPosition = wristMotors.get_position();

    int endGoal = (wristPosition/2)*(20/16);

    endEffectorSpin.move_absolute(-endGoal, 80);
}
    */