#include "subsystems/endEffector.h"
#include "main.h"
#include "subsystems/wrist.h"
namespace endEff{
pros::Motor endEffectorScore(17,
    pros::v5::MotorGears::green,
    pros::v5::MotorUnits::degrees);

pros::Motor endEffectorSpin(
    18,
    pros::v5::MotorGears::green,
    pros::v5::MotorUnits::degrees
);

double spinAdjustment = 0;
namespace {
    double spinPosition = 0;
    int spinRPM = 200; //5.5W Motors act as Green Carts, 200 Max
    int scoreSpeed = 0;
}
void initialize(){
    endEffectorScore.tare_position();
    endEffectorScore.set_brake_mode(pros::MotorBrake::hold);
    endEffectorSpin.tare_position();
    endEffectorSpin.set_brake_mode(pros::MotorBrake::hold);
}
void set_position_spin(double position, int RPM)
{
    spinPosition = position;
    spinRPM = RPM;
}
void set_position_relative_spin(double position, int RPM)
{
    spinPosition = spinPosition + position;
    spinRPM = RPM;
}
void set_score_speed(int speed)
{
    scoreSpeed = speed;
}
void periodic()
{
    if(endEffectorSpin.get_position() != PROS_ERR_F){endEffectorSpin.move_absolute(spinPosition-spinAdjustment, spinRPM);}
    endEffectorScore.move(scoreSpeed);
}
}       





/* Attempt at Keeping the End Effecter Parallel to the Ground In Real Time
void autoSpinLevel(){
    int wristPosition = wristMotors.get_position();

    int endGoal = (wristPosition/2)*(20/16);

    endEffectorSpin.move_absolute(-endGoal, 80);
}
    */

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