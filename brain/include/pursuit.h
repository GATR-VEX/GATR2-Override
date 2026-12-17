// pursuit.h
// Pure pursuit on the mecanum drive. Field frame, inches and degrees, pose
// from the localizer.

#pragma once
#include <vector>

#include "commands/command_ptr.h"

class Drivetrain;

namespace pursuit
{

struct Point {
    double x = 0; // in
    double y = 0; // in
};

using Path = std::vector<Point>; // in order, from wherever the robot is

struct Settings {
    double lookahead         = 12;   // in
    double max_speed         = 0.6;  // drive output, 0..1
    double min_speed         = 0.12; // drive output, until within end_tolerance
    double turn_gain         = 0.02; // drive output per deg of heading error
    double end_tolerance     = 1;    // in
    double heading_tolerance = 2;    // deg
};

// Drives through the path and stops on its last point, facing heading (deg).
CommandPtr follow(Drivetrain& drivetrain, Path path, double heading, Settings settings = {});

} // namespace pursuit
