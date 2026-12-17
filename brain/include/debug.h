// debug.h
// Debug output while testing. The pose on the controller screen, and a report
// on the terminal: `pros terminal` with the Brain on USB.

#pragma once
#include <cstdint>

namespace debug
{

// Starts the Debug task. Call first in initialize(), so a hang later in
// initialize() still shows on the terminal.
void start();

// One line on the terminal, printf style, prefixed with seconds since boot.
void log(const char* format, ...) __attribute__((format(printf, 1, 2)));

// Once per scheduler loop. loop_us: how long Scheduler::run() took.
// drive_command: what the drivetrain is running, a string literal.
void noteSchedulerLoop(uint32_t loop_us, const char* drive_command);

} // namespace debug
