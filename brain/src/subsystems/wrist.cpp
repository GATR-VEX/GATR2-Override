#include "subsystems/wrist.h"
#include "main.h"

namespace wrist
{
pros::Motor wrist1(
    {-19}, 
    pros::v5::MotorGears::red,
    pros::v5::MotorUnits::degrees
);
pros::Motor wrist2(
    {20}, 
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
    wrist1.tare_position();
    wrist1.set_brake_mode(pros::MotorBrake::hold);
    wrist2.tare_position();
    wrist2.set_brake_mode(pros::MotorBrake::hold);
}

bool previousWrist1 = true;
bool previousWrist2 = true;
bool wrist1Connected = true;
bool wrist2Connected = true;
double motor1Lag = 0;
double motor2Lag = 0;
double lastKnown1 = 0;
double lastKnown2 = 0;
double wrist2Pos = 0;
double wrist1Pos = 0;
void validateConnection(){
    wrist2Pos = wrist2.get_position();
    wrist1Pos = wrist1.get_position();
    if(wrist1Pos == PROS_ERR_F)
    {
        wrist1Connected = false;
    }
    else{
        wrist1Connected = true;
    }
    if(wrist2Pos == PROS_ERR_F)
    {
        wrist2Connected = false;
    }
    else{
        wrist2Connected = true;
    }

    if (wrist1Connected && !previousWrist1) {
        if(wrist2Pos == PROS_ERR_F)
        {
        motor1Lag = lastKnown2 + motor2Lag;
        }
        else
        {
        motor1Lag = wrist2Pos + motor2Lag;
        }
    }
    if (wrist2Connected && !previousWrist2) {
        if(wrist1Pos == PROS_ERR_F)
        {
        motor2Lag = lastKnown1 + motor1Lag;
        }
        else
        {
        motor2Lag = wrist1Pos + motor1Lag;
        }
    }

    previousWrist1 = wrist1Connected;
    previousWrist2 = wrist2Connected;
    if(wrist1Pos != PROS_ERR_F){lastKnown1 = wrist1Pos;}
    if(wrist2Pos != PROS_ERR_F){lastKnown2 = wrist2Pos;}
   
}

void periodic()
{
    validateConnection();
    if(wrist1Pos != PROS_ERR_F){
    wrist1.move_absolute(wristSetPosition-wristAdjustment-motor1Lag, wristSpeed);
    }
    if(wrist2Pos != PROS_ERR_F){
    wrist2.move_absolute(wristSetPosition-wristAdjustment-motor2Lag, wristSpeed);
    }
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