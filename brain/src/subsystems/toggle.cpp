#include "subsystems/toggle.h"
#include "api.h"

pros::Motor toggleMotor(
    {13}, //13 is Temporary, if having issues you should probably change it back to 20
    pros::v5::MotorGears::red,
    pros::v5::MotorUnits::degrees
);