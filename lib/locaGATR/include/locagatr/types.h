// types.h
// Pose and motion. Inches and degrees. Field: +x right, +y up, heading
// counterclockwise from +x. Robot: +x forward, +y left. Portable.

#pragma once

namespace locagatr
{

struct Pose {
    double x       = 0; // in
    double y       = 0; // in
    double heading = 0; // deg, [0, 360)
    double pitch   = 0; // deg, from the IMU
    double roll    = 0; // deg, from the IMU
};

// Robot frame motion over one tick, along the arc.
struct BodyMotion {
    double forward = 0; // in
    double left    = 0; // in
    double turn    = 0; // deg counterclockwise
};

// Robot frame speed, same axes as BodyMotion.
struct Velocity {
    double forward = 0; // in/s
    double left    = 0; // in/s
    double turn    = 0; // deg/s counterclockwise
};

} // namespace locagatr
