#include "subsystems/elevator.h"
#include "main.h"

namespace elevator {
    pros::MotorGroup leftMotors(
        {12, -11},
        pros::v5::MotorGears::blue,
        pros::v5::MotorUnits::degrees);

    pros::MotorGroup rightMotors(
        {-8, 3},
        pros::v5::MotorGears::blue,
        pros::v5::MotorUnits::degrees);


    //Runs In Main initialize(), Sets Motor Positions to 0
    void initialize(){
        leftMotors.tare_position_all();
        rightMotors.tare_position_all();
        leftMotors.set_brake_mode(pros::MotorBrake::brake);
        rightMotors.set_brake_mode(pros::MotorBrake::brake);
    }

    //Sets Position of Lift Absolute
    void set_position(double position){
        leftMotors.move_absolute(position, 500);
        rightMotors.move_absolute(position, 500);
    }
    //Sets Position of Lift Absolute
    void set_position_relative(double position){
        leftMotors.move_relative(position, 500);
        rightMotors.move_relative(position, 500);
    }

    //Had to Overengineer this to Make it non-blocking
    //Enum Used for Zeroing Switch Statement
    enum class resetState{
        disabled,
        lowering,
        tensioning,
    };
    resetState reset_State = resetState::disabled;
    int resetStartTime = 0;
    int lowerStartTime = 0;

    //Runs Periodically So its not Blocking but Uses Switch Cases to Zero the Lift
    //******I NEED TO ADD A TIMEOUT FEATURE TO THE END OF THE lowering CASE ********
    void zero()
    {
        switch (reset_State)
        {
            case resetState::disabled:
                break;
            case resetState::lowering:
            
                if ((leftMotors.get_position() <= -98 &&
                rightMotors.get_position() <= -98) || pros::millis() - lowerStartTime >= 1600) {

                leftMotors.move(20); //Speed of 10 Simply Isn't Powerful enough to move the lift so it hard-stops itself
                rightMotors.move(20);

                resetStartTime = pros::millis();

                reset_State = resetState::tensioning;
                }
                break;
            case resetState::tensioning:
                if (pros::millis() - resetStartTime >= 2000) 
                {

                leftMotors.move(0);
                rightMotors.move(0);

                leftMotors.tare_position_all();
                rightMotors.tare_position_all();

                reset_State = resetState::disabled;
                }
                break;            
        }
    }

    bool isLiftHeld = false;
    int leftHoldPosition = 0;
    int rightHoldPosition = 0;
//Handles Inputs for Lift(Unsure if these will be here or in scoreMacros.cpp) and Zeroing the Lift, Evenetually PID Too
void periodic(){
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y))
    {
        reset_State = resetState::lowering;
        lowerStartTime = pros::millis();
        elevator::set_position(-100);
    }
    
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_A))
    {
        isLiftHeld = true;
        if(leftMotors.get_position()<3400)
        {
        leftMotors.move(127);
        rightMotors.move(127);
        }
        else{
        leftMotors.move(0);
        rightMotors.move(0);
        }
        reset_State = resetState::disabled;
    }
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B))
    {
        isLiftHeld = true;
        if(leftMotors.get_position() > 0){
        leftMotors.move(-70);
        rightMotors.move(-70);
        }
        else{
        leftMotors.move_absolute(0, 35);
        rightMotors.move_absolute(0, 35);
        }
        reset_State = resetState::disabled;
    }
    else{
    if (isLiftHeld)
    {
        leftMotors.move(0);
        rightMotors.move(0);
        leftHoldPosition = leftMotors.get_position();
        rightHoldPosition = rightMotors.get_position();
        isLiftHeld=false;
        leftMotors.move_absolute(leftHoldPosition, 35);
        rightMotors.move_absolute(rightHoldPosition, 35);
    }
    }
        elevator::zero();
        
        
}
}
