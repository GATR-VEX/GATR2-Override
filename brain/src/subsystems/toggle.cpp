#include "subsystems/toggle.h"

// Not wired in yet. Port 13 is the arm now; 20 per the old note.
// No gearset or units, so nothing is sent at startup. Wants red, degrees.
pros::Motor toggleMotor(20);