#include "subsystems/wrist.h"
#include "main.h"

namespace wrist
{
pros::MotorGroup wristMotors(
    {-19, 20}, 
    pros::v5::MotorGears::red,
    pros::v5::MotorUnits::degrees
);

double wristAdjustment = 0;
namespace {
		double wristSetPosition = 0.0;	
        int wristSpeed = 100;
	}


void set_position(double position, int speed){
    wristSetPosition = position;
    wristSpeed = speed;
}
void set_position_relative(double position)
{
    wristSetPosition = wristSetPosition + position;
}
void initialize()
{
    wristMotors.tare_position_all();
    wristMotors.set_brake_mode(pros::MotorBrake::hold);
}
void periodic()
{
    wristMotors.move_absolute(wristSetPosition-wristAdjustment, wristSpeed);
}

}
    
//Being Replaced With adjustMode
/*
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
    */