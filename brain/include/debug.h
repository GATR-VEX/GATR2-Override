// debug.h
// Debug output while testing. The pose on the controller screen, and a report
// on the terminal: `pros terminal` with the Brain on USB.

#pragma once
#include <cstdint>
#include <string>

namespace debug
{

// Starts the Debug task. Call first in initialize(), so a hang later in
// initialize() still shows on the terminal.
void start();

// One line on the terminal, printf style, prefixed with seconds since boot.
void log(const char* format, ...) __attribute__((format(printf, 1, 2)));

// Once per scheduler loop. loop_us: how long Scheduler::run() took.
void noteSchedulerLoop(uint32_t loop_us);

// What each subsystem is running, one line. Call when it changes.
void noteCommands(const std::string& summary);

// Whether the localizer's pose is live. "localizer running" only meant it
// started: with the board unplugged it keeps running and x, y freeze.
struct LocalizerHealth {
    bool        xy_live;      // control board streaming: x and y follow the robot
    bool        heading_live; // IMU reading: the heading follows the robot
    const char* text;         // one line for the Brain screen
};
LocalizerHealth localizerHealth();

} // namespace debug
