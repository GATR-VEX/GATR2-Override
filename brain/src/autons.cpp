// autons.cpp
// EZ-Template docs: ez-robotics.github.io/EZ-Template. Distances in inches,
// angles in degrees clockwise (EZ-Template's frame, see chassis.cpp), speeds
// out of 127.

#include "autons.h"

#include <cmath>

#include "chassis.h"

namespace autons
{
namespace
{

constexpr int kDriveSpeed = 110;
constexpr int kTurnSpeed  = 90;

// What autonomous() runs. There is no selector on the Brain screen: EZ-Template's
// needs liblvgl, which this project does not install.
constexpr auto kSelected = odomTest;

} // namespace

// EZ-Template's example values, untuned for this robot.
void setConstants() {
    // P, I, D (and start I for turns)
    chassis.pid_drive_constants_set(20.0, 0.0, 100.0);        // forward and back, odom or not
    chassis.pid_heading_constants_set(11.0, 0.0, 20.0);       // holds the heading while driving straight
    chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);    // turns in place
    chassis.pid_swing_constants_set(6.0, 0.0, 65.0);          // swings
    chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);   // steering in odom moves
    chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5); // steering in boomerang moves

    // Exit conditions: small exit time, small error, big exit time, big error,
    // velocity exit time, stall (mA) exit time.
    chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
    chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
    chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
    chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
    chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);
    chassis.pid_turn_chain_constant_set(3_deg);
    chassis.pid_swing_chain_constant_set(5_deg);
    chassis.pid_drive_chain_constant_set(3_in);

    // Slew: how far the robot ramps up at the start of a move, and from what speed.
    chassis.slew_turn_constants_set(3_deg, 70);
    chassis.slew_drive_constants_set(3_in, 70);
    chassis.slew_swing_constants_set(3_in, 80);

    chassis.odom_turn_bias_set(0.9);            // turning over driving in odom moves, at most 1
    chassis.odom_look_ahead_set(7_in);          // pure pursuit look ahead
    chassis.odom_boomerang_distance_set(16_in); // furthest the boomerang carrot sits from the target
    chassis.odom_boomerang_dlead_set(0.625);    // how hard boomerang moves swing in at the end

    chassis.pid_angle_behavior_set(ez::shortest); // turns take the short way round
}

void run() { kSelected(); }

void driveTest() {
    chassis.pid_drive_set(24_in, kDriveSpeed, true);
    chassis.pid_wait();
    chassis.pid_drive_set(-24_in, kDriveSpeed, true);
    chassis.pid_wait();
}

void turnTest() {
    // Absolute headings: 90 deg clockwise of where the robot started, then back.
    const double start = chassis.odom_theta_get();
    chassis.pid_turn_set(start + 90, kTurnSpeed);
    chassis.pid_wait();
    chassis.pid_turn_set(start, kTurnSpeed);
    chassis.pid_wait();
}

void odomTest() {
    // To the point 24 in straight ahead, then back to the start in reverse.
    // Points without a heading: the robot just drives to them.
    const ez::pose start = chassis.odom_pose_get();
    const double   angle = ez::util::to_rad(start.theta);
    const ez::pose ahead{start.x + 24 * std::sin(angle), start.y + 24 * std::cos(angle)};
    const ez::pose back{start.x, start.y};

    chassis.pid_odom_set({ahead, ez::fwd, kDriveSpeed}, true);
    chassis.pid_wait();
    chassis.pid_odom_set({back, ez::rev, kDriveSpeed}, true);
    chassis.pid_wait();
}

} // namespace autons
