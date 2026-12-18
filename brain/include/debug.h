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

// How fast things arrived over the last 200 ms, per second. Expect the
// localizer at its rate_hz (100) and the board at 500 frames/s.
struct LocalizerRates {
    uint32_t tick_hz    = 0; // localizer ticks
    uint32_t frame_hz   = 0; // good frames from the control board
    uint32_t dropped_hz = 0; // frames that failed their check
    uint32_t overruns   = 0; // ticks that ran long, this window
    uint32_t stale      = 0; // of the window's 20 ms checks, how many found the board not streaming
};
LocalizerRates localizerRates();

} // namespace debug
