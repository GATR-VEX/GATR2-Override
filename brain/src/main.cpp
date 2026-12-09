#include "main.h"

#include <cstdio>

#include "localization.h"
#include "drive.h"
#include "subsystems/wrist.h"
#include "subsystems/elevator.h"
#include "subsystems/endEffector.h"
#include "subsystems/subsystem.h"
#include "scoreMacros.h"

// Against the red wall, halfway up it, facing blue. docs/field-frame.md.
constexpr locagatr::Pose kStartPose{7.5, 69.5, 0};

// Brain screen refresh.
constexpr uint32_t kScreenPeriodMs = 100;

void initialize() {
    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "IMU calibrating, keep still");

    const bool started = localizer.start(); // about 2 s
    std::printf("%s\n", localizer.describe().c_str());
    localizer.setPose(kStartPose); // place the robot there before running

    const char* state = started ? "localizer running" : "localizer did not start, see terminal";
    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "%-48s", state);

    elevator::rightMotors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    elevator::leftMotors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    endEffectorSpin.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD); //Removes Most of Weird Differential Effect, but having disabled allows for shenanagins on the field
    endEffectorScore.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    subsystems::initializeAll();
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}


pros::Controller master(pros::E_CONTROLLER_MASTER);

void opcontrol() {
    uint32_t last_screen_ms = 0;

    subsystems::ControllerState input; // the last loop's, to find presses
    while (true) {
        if (pros::millis() - last_screen_ms >= kScreenPeriodMs) {
            last_screen_ms = pros::millis();

            const auto pose     = localizer.getPose();     // x, y in; heading, pitch, roll deg
            const auto velocity = localizer.getVelocity(); // forward, left in/s; turn deg/s

            // Fixed widths, so a shorter number covers the last one.
            pros::screen::print(pros::E_TEXT_MEDIUM, 1, "x %8.2f  y %8.2f  h %6.1f", pose.x, pose.y,
                                pose.heading);
            pros::screen::print(pros::E_TEXT_MEDIUM, 2, "pitch %6.1f  roll %6.1f", pose.pitch,
                                pose.roll);
            pros::screen::print(pros::E_TEXT_MEDIUM, 3, "fwd %7.1f  left %7.1f  turn %7.1f",
                                velocity.forward, velocity.left, velocity.turn);

        
        }
        mecanumArcadeDrive();
        manualEndEffectorControl();
        displayPositions();
        macroCheck();
        elevator::periodic();

        input = subsystems::readController(master, input);
        subsystems::handleInputAll(input);
        subsystems::runAll();

        pros::delay(20);
    }
}
