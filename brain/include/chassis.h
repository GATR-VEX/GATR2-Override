// chassis.h
// The drive: EZ-Template, with its pose from the localizer.

#pragma once
#include "EZ-Template/api.hpp"

extern ez::Drive chassis;

// Hands the chassis the localizer's pose. Once, in initialize(), after
// localizer.start() and before chassis.initialize().
void connectChassisToLocalizer();
