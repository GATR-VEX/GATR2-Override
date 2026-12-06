#include "main.h"

#include <cstdio>
#include <string_view>

#include "localization.h"
#include "locagatr/report.h"
#include "navigatr/Follower.hpp"
#include "drive.h"

// Against the red wall, halfway up it, facing blue. docs/field-frame.md.
constexpr locagatr::Pose kStartPose{7.5, 69.5, 0};

// Brain screen refresh.
constexpr uint32_t kScreenPeriodMs = 100;

namespace
{

// Padded so a shorter line covers the last one.
void screenLine(int line, std::string_view text) {
    pros::screen::print(pros::E_TEXT_MEDIUM, line, "%-*.*s", locagatr::kReportWidth,
                        static_cast<int>(text.size()), text.data());
}

// The localizer report on the Brain screen, a line each.
void showReport() {
    static int shown = 0; // lines last time, cleared if this one is shorter

    const auto       report = localizer.describe();
    std::string_view text   = report;
    int              line   = 0;
    while (!text.empty()) {
        const auto end = text.find('\n');
        screenLine(line++, text.substr(0, end));
        text.remove_prefix(end == std::string_view::npos ? text.size() : end + 1);
    }
    for (int blank = line; blank < shown; ++blank) {
        screenLine(blank, "");
    }
    shown = line;
}

} // namespace

void initialize() {
    screenLine(0, "IMU calibrating, keep still");

    localizer.start(); // about 2 s
    std::printf("%s\n", localizer.describe().c_str());
    localizer.setPose(kStartPose); // place the robot there before running

    showReport();
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}


pros::Controller master(pros::E_CONTROLLER_MASTER);

void opcontrol() {
    uint32_t last_screen_ms = 0;
    while (true) {
        if (pros::millis() - last_screen_ms >= kScreenPeriodMs) {
            last_screen_ms = pros::millis();
            showReport();
            mecanumArcadeDrive();
        }
        pros::delay(20);
    }
}
