#include "subsystems/toggle.h"

// The toggle is off the robot for now; its motors are not plugged in. Kept for
// when it comes back. Port 20 is only a free port to park it on, and with no
// gearset or units nothing is sent to it. Wants red, degrees.
pros::Motor toggleMotor(20);