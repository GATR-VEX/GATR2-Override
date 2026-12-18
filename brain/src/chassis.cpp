// chassis.cpp
// The drive, run by EZ-Template (lib/EZ-Template), with its pose from the
// localizer. EZ-Template never touches the IMU here.

#include "chassis.h"

#include <cmath>
#include <mutex>

#include "localization.h"
#include "pros/rtos.hpp"

/*
 * Tank drive on omni wheels. Same motors as Rohan's mecanum drivetrain
 * (subsystems/drivetrain.cpp): left front {2, -7} and back {-10, 6}, right
 * front {-1, 4} and back {-5, 9}. A minus reverses the motor, so positive
 * drives forward on both sides.
 * Blue cartridges (600 rpm) straight to the wheels. Wheel diameter is a guess:
 * the old code only says "Example: 4-inch wheels". It only matters to
 * EZ-Template's drive distance PID, which counts motor turns.
 */
ez::Drive chassis(
    {2, -7, -10, 6}, // left
    {-1, 4, -5, 9},  // right
    18,              // VEX IMU, the localizer's. Unused once connected
    4.0,             // wheel diameter, in. Unconfirmed
    600);            // cartridge rpm, 1:1 to the wheels

namespace
{

/*
 * Frames. The localizer's field frame: x toward the far alliance, y left,
 * heading counterclockwise from +x, in [0, 360). EZ-Template's: x right, y
 * forward at theta 0, theta clockwise and not wrapped. Same origin, inches:
 *   EZ x = -field y,  EZ y = field x,  EZ theta = -field heading, unwrapped.
 */

pros::Mutex heading_mutex;
double      last_heading = 0; // deg, field, as last read
double      ez_theta     = 0; // deg, EZ, unwrapped

ez::pose getPose() {
    const auto pose = localizer.getPose();
    std::lock_guard lock(heading_mutex);
    ez_theta -= std::remainder(pose.heading - last_heading, 360.0);
    last_heading = pose.heading;
    return {-pose.y, pose.x, ez_theta};
}

void setPose(ez::pose pose) {
    double heading = std::fmod(-pose.theta, 360.0);
    if (heading < 0) {
        heading += 360.0;
    }
    localizer.setPose(pose.y, -pose.x, heading); // waits for the localizer to take it
    std::lock_guard lock(heading_mutex);
    last_heading = heading;
    ez_theta     = pose.theta;
}

} // namespace

void connectChassisToLocalizer() { chassis.odom_external_set(getPose, setPose); }
