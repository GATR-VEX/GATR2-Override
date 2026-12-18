// autons.h
// Autonomous routines for the drive, by EZ-Template (chassis.h).

#pragma once

namespace autons
{

// EZ-Template's PID constants and exit conditions. Once, in initialize().
void setConstants();

// Runs the selected routine; see kSelected in autons.cpp. From autonomous().
void run();

// Tests, each starting wherever the robot is and ending about where it began.
void driveTest(); // 24 in forward and back on the motor encoders
void turnTest();  // turn 90 deg and back, on the localizer's heading
void odomTest();  // 24 in forward and back to points, on the localizer's pose

} // namespace autons
