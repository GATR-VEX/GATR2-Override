// robot.h
// What is on the robot: tracking wheels and drive motors. Inches.

#pragma once
#include <cstdint>
#include <vector>

namespace gatr2
{

enum class Axis : uint8_t {
    kForward,  // rolls when the robot drives forward
    kSideways, // rolls when the robot strafes left
};

struct TrackingWheel {
    const char* name           = ""; // its measurement's name
    uint8_t     port           = 0;  // control board connector, 0 = TW0
    Axis        axis           = Axis::kForward;
    double      counts_per_rev = 0;  // decoded counts per wheel turn
    double      diameter       = 0;
    int         direction      = 1;  // -1 if it counts down driving forward or strafing left
    double      offset         = 0;  // forward wheels: left of center. Sideways: ahead of center
};

// Motor ports by corner, as PROS MotorGroup ports: negative is reversed, so
// every motor turns positive driving forward. A tank drive lists its left
// motors under front_left and its right under front_right.
struct DriveMotors {
    std::vector<int8_t> front_left;
    std::vector<int8_t> front_right;
    std::vector<int8_t> back_left;
    std::vector<int8_t> back_right;
    double              gear_ratio     = 1.0; // wheel turns per motor output turn
    double              wheel_diameter = 0;
    bool                mecanum        = false;
};

} // namespace gatr2
