#include "subsystems/toggle.h"

// Not fitted. Port 20 is unused, and with no gearset or units set nothing is
// sent to it. The mechanism takes a red gearset, in degrees.
pros::Motor toggleMotor(20);