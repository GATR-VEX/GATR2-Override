#include "scoreMacros.h"
#include "subsystems/endEffector.h"
#include "subsystems/wrist.h"
#include "subsystems/endEffector.h"
#include "main.h"

//Function to Display Position of Motors to Save for a Macro, Works Best When Commenting Out Manual Control and Removing Motors from Hold Brake Mode
void displayPositions(){
    master.print(0, 0, "W: %.1f, S:%.1f, L:", wristMotors.get_position(), endEffectorSpin.get_position());
}


//For All Macros, flipExcess Accounts for the Increased Rotation Value of the Motor Caused from using the 180 Degree Flip Button

//Moves Arm Up, This Prepares to Bring it Down and Score, or Pulls Up and Away from a Score, Also Kind of Works to score in Medium and High Goals
void highArm(){
    wristMotors.move_absolute(500, 80);
    endEffectorSpin.move_absolute(85+flipExcess, 100);
    //Lift(0);
}

//Sets Robot to Default Position, Makes it Ready to Match Load
void reset()
{
    endEffectorSpin.move_absolute(0, 127);
    wristMotors.move_absolute(0+flipExcess, 10);
}

//Arm Comes Down and Ready to Score a Cone in Low Goal
void firstConeLow(){
    wristMotors.move_absolute(150, 30);
    endEffectorSpin.move_absolute(30+flipExcess, 100);
}

//Function Called Repeatedly in Main to Run Macros
void macroCheck(){
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN))
    {
        highArm();
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
    {
        reset();
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
    {
        firstConeLow();
    }
}