// display.h
// The pose on the Brain screen and the controller, in src/display.cpp.

#pragma once

// Shows the pose and the localizer's status on the Brain screen and one row of
// the controller. Call it at most every 50 ms: the controller takes no more.
void updateDisplay();

// One line of text on the Brain screen; lines 0 to 4 are the status.
void message(int line, const char* text);
