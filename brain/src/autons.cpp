// autons.cpp
// EZ-Template docs: ez-robotics.github.io/EZ-Template. Distances in inches,
// angles in degrees clockwise (EZ-Template's frame, see chassis.cpp), speeds
// out of 127.

#include "autons.h"

#include <atomic>
#include <cmath>

#include "chassis.h"
#include "debug.h"
#include "pros/rtos.hpp"

namespace autons
{
namespace
{

constexpr int kDriveSpeed = 110;
constexpr int kTurnSpeed  = 90;

// What autonomous() runs
constexpr auto kSelected = odomTest;

// The trace: EZ-Template's state on the terminal every 40 ms while a routine runs.
constexpr uint32_t   kTraceMs = 40;
std::atomic<bool>    tracing{false};
std::atomic<const char*> step_name{""};

const char* modeName(ez::e_mode mode) {
    switch (mode) {
        case ez::DISABLE: return "off";
        case ez::SWING: return "swing";
        case ez::TURN: return "turn";
        case ez::TURN_TO_POINT: return "turn-pt";
        case ez::DRIVE: return "drive";
        case ez::POINT_TO_POINT: return "ptp";
        case ez::PURE_PURSUIT: return "pp";
        default: return "?";
    }
}

// x, y, theta in EZ-Template's frame. xy err: distance left, signed. ang err:
// heading error, deg. L, R: volts on the first motor of each side.
void trace(void*) {
    while (tracing) {
        const auto pose = chassis.odom_pose_get();
        debug::log("auton %-6s %-7s | ez x %7.2f y %7.2f th %7.1f | xy err %6.2f out %6.1f | ang err %6.1f out %6.1f | "
                   "L %+5.1f R %+5.1f",
                   step_name.load(), modeName(chassis.drive_mode_get()), pose.x, pose.y, pose.theta,
                   chassis.xyPID.error, chassis.xyPID.output, chassis.current_a_odomPID.error,
                   chassis.current_a_odomPID.output, chassis.left_motors[0].get_voltage() / 1000.0,
                   chassis.right_motors[0].get_voltage() / 1000.0);
        pros::delay(kTraceMs);
    }
}

// Names the step in the trace and logs where it is going.
void step(const char* name, const ez::pose& target) {
    step_name = name;
    debug::log("auton step %s: to ez x %.2f y %.2f th %.1f", name, target.x, target.y, target.theta);
}

} // namespace

// PID constants, exit conditions, slew and odom settings.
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

void run() {
    tracing = true;
    pros::Task trace_task(trace, nullptr, "Auton trace");
    kSelected();
    tracing = false;
    debug::log("auton done");
}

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
    // 36 in straight ahead, facing the start heading, then back to the start in
    // reverse, ending 25 deg clockwise of it. Points with a heading are
    // boomerang moves.
    const ez::pose start = chassis.odom_pose_get();
    const double   angle = ez::util::to_rad(start.theta);
    const ez::pose ahead{start.x + 36 * std::sin(angle), start.y + 36 * std::cos(angle), start.theta};
    const ez::pose back{start.x, start.y, start.theta + 25};

    step("out", ahead);
    chassis.pid_odom_set({ahead, ez::fwd, kDriveSpeed}, true);
    chassis.pid_wait();
    step("back", back);
    chassis.pid_odom_set({back, ez::rev, kDriveSpeed}, true);
    chassis.pid_wait();
}

} // namespace autons
