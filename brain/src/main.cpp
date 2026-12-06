#include "main.h"

#include <cstdio>

#include "display.h"
#include "localization.h"

// Against the red wall, halfway up it, facing blue. docs/field-frame.md.
constexpr locagatr::Pose kStartPose{7.5, 69.5, 0};

void initialize() {
    message(0, "IMU calibrating, keep still");

    const bool started = localizer.start(); // about 2 s
    std::printf("%s\n", localizer.describe().c_str());
    localizer.setPose(kStartPose); // place the robot there before running

    startDisplay();
    if (!started) {
        message(6, "localizer: a stage failed, see terminal");
    }
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {
    while (true) {
        pros::delay(20);
    }
}
