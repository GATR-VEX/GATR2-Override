#include "adjustMode.h"
#include "main.h"
#include "subsystems/wrist.h"
#include "subsystems/endEffector.h"

//Adjust Mode can be Used to Adjust the End Effecterand Wrist Mid-Match if they Come out of Alignment
//You Hold Down X and then Use the Bumpers to Adjust In One Direction Or The Other
//This could Become Obsolete if We Fix Lots of Mechanical Issues and Maybe some Code Workarounds
//Either Way it Is Helpful for Testing As Well

int wristIncrement = 15;
int spinIncrement = 5;

void adjustWrist()
{
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1))
    {
        wrist::wristAdjustment = wrist::wristAdjustment - wristIncrement;
    }
    else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2))
    {
        wrist::wristAdjustment = wrist::wristAdjustment + wristIncrement;
    }
}

void adjustEndEffector()
{
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1))
    {
        endEff::spinAdjustment = endEff::spinAdjustment - spinIncrement;
    }
    else if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2))
    {
        endEff::spinAdjustment = endEff::spinAdjustment + spinIncrement;
    }
}

void activateAdjustMode(){
    adjustEndEffector();
    adjustWrist();
}