#include "scoreMacros.h"
#include "subsystems/endEffector.h"
#include "subsystems/wrist.h"
#include "subsystems/endEffector.h"
#include "subsystems/elevator.h"
#include "main.h"
#include "subsystems/toggle.h"
#include "adjustMode.h"


//Function to Display Position of Motors to Save for a Macro, Works Best When Commenting Out Manual Control and Removing Motors from Hold Brake Mode
void displayPositions(){
    master.print(0, 0, "W:%.1fS:%.1fL:%.1f", wrist::wrist1.get_position() + wrist::motor1Lag, wrist::wrist2.get_position() + wrist::motor2Lag, elevator::leftMotors.get_position(), elevator::rightMotors.get_position());
}


//For All Macros, flipExcess Accounts for the Increased Rotation Value of the Motor Caused from using the 180 Degree Flip Button

//Moves Arm Up, This Prepares to Bring it Down and Score, or Pulls Up and Away from a Score, Also Kind of Works to score in Medium and High Goals
void scoreHigh(){
    wrist::set_position(260, 100);
    endEff::set_position_spin(160, 200);
}

//Sets Robot to Default Position, There are No Hardstops Consistently for Wrist and End Effector so Using This Doesnt Really Make Sense
void reset()
{
    endEff::set_position_spin(0, 200);
    wrist::set_position(0, 60);
}

//Arm Comes Down and Ready to Score a Cone in Low Goal
void scoreLow(){
    wrist::set_position(82, 70);
    endEff::set_position_spin(55, 200);
}

void groundPickup(){ //Level to lower down on cones on the ground(Not Done Yet, Lowering the Lift with scoreLow works Well too)
    wrist::set_position(120, 70);
    endEff::set_position_spin(60, 200);
}

void matchLoad(){ //Pretty Optimal SetPoints for Matchloading(Not Made Yet, scoreLow Works Pretty Well)
    wrist::set_position(120, 70);
    endEff::set_position_spin(60, 200);
}

//Function Called Repeatedly in Main to Run Macros
void macroCheck(){
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN))
    {
        scoreHigh();
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
    {
        scoreLow();
    }
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X))
    {
        activateAdjustMode();
    }
    if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L1) && !master.get_digital(pros::E_CONTROLLER_DIGITAL_X))
    {
        endEff::set_score_speed(127);
    }
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2) && !master.get_digital(pros::E_CONTROLLER_DIGITAL_X))
    {
        endEff::set_score_speed(-127);
    }
    else
    {
        endEff::set_score_speed(0);
    }
    if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP))
    {
        endEff::spinAdjustment = endEff::spinAdjustment + 225;
    }
    
    
}