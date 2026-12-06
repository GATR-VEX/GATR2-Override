// robot.h
// What is on the robot: tracking wheels. Inches.

#pragma once
#include <cstdint>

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

} // namespace gatr2
