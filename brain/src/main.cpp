#include "main.h"

#include <cstdio>

#include "display.h"
#include "localization.h"
#include "drive.h"

// Against the red wall, halfway up it, facing blue. docs/field-frame.md.
constexpr locagatr::Pose kStartPose{7.5, 69.5, 0};

// Screen and controller refresh. 50 or more: the controller takes no faster.
constexpr uint32_t kDisplayPeriodMs = 100;

void initialize() {
    message(0, "IMU calibrating, keep still");

    const bool started = localizer.start(); // about 2 s
    std::printf("%s\n", localizer.describe().c_str());
    localizer.setPose(kStartPose); // place the robot there before running

    message(0, "IMU ready");
    if (!started) {
        message(6, "localizer did not start, see terminal");
    }
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}


pros::Controller master(pros::E_CONTROLLER_MASTER);

void opcontrol() {
    uint32_t last_display_ms = 0;
    while (true) {
        if (pros::millis() - last_display_ms >= kDisplayPeriodMs) {
            last_display_ms = pros::millis();
            updateDisplay();
            mecanumArcadeDrive();
        }
        pros::delay(20);
    }
}
