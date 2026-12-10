#include "scoreMacros.h"
#include "subsystems/endEffector.h"
#include "subsystems/wrist.h"
#include "subsystems/endEffector.h"
#include "subsystems/elevator.h"
#include "main.h"

pros::Motor toggle(
    {13}, //13 is Temporary, if having issues you should probably change it back to 20
    pros::v5::MotorGears::red,
    pros::v5::MotorUnits::degrees
);

//Function to Display Position of Motors to Save for a Macro, Works Best When Commenting Out Manual Control and Removing Motors from Hold Brake Mode
void displayPositions(){
    master.print(0, 0, "W:%.1fS:%.1fL:%.1f", wristMotors.get_position(), endEffectorSpin.get_position(), elevator::leftMotors.get_position(), elevator::rightMotors.get_position());
}


//For All Macros, flipExcess Accounts for the Increased Rotation Value of the Motor Caused from using the 180 Degree Flip Button

//Moves Arm Up, This Prepares to Bring it Down and Score, or Pulls Up and Away from a Score, Also Kind of Works to score in Medium and High Goals
void scoreHigh(){
    wristMotors.move_absolute(220, 100);
    endEffectorSpin.move_absolute(140+flipExcess, 200);
    //Lift(0);
}

//Sets Robot to Default Position, Makes it Ready to Match Load
void reset()
{
    endEffectorSpin.move_absolute(0+flipExcess, 200);
    wristMotors.move_absolute(0, 60);
}

//Arm Comes Down and Ready to Score a Cone in Low Goal
void scoreLow(){
    wristMotors.move_absolute(42, 70);
    endEffectorSpin.move_absolute(15+flipExcess, 200);
}

void groundPickup(){ //Level to lower down on cones on the ground
    wristMotors.move_absolute(120, 70);
    endEffectorSpin.move_absolute(60+flipExcess, 200);
}

void matchLoad(){ //Pretty Optimal SetPoints for Matchloading
    wristMotors.move_absolute(120, 70);
    endEffectorSpin.move_absolute(60+flipExcess, 200);
}

//Function Called Repeatedly in Main to Run Macros
void macroCheck(){
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN))
    {
        scoreHigh();
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
    {
        reset();
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT))
    {
        scoreLow();
    }
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_X))
    {
        toggle.move(127);
    }
    else{
        toggle.move(0);
    }
    
}