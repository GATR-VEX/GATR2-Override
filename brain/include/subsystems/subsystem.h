#pragma once

#include <cstdint>
#include <vector>

#include "api.h"

namespace subsystems
{

using Ports = std::vector<std::int8_t>; // negative: reversed

// One button, this loop.
struct Button {
    bool held    = false;
    bool pressed = false; // went down this loop
};

// The controller, read once per loop so every subsystem sees the same input.
struct ControllerState {
    // Sticks, -127 to 127.
    std::int32_t left_x  = 0;
    std::int32_t left_y  = 0;
    std::int32_t right_x = 0;
    std::int32_t right_y = 0;

    Button l1, l2, r1, r2;
    Button up, down, left, right;
    Button x, b, y, a;
};

// last is the previous loop's state, to find presses.
ControllerState readController(pros::Controller& controller, const ControllerState& last);

// Base of every subsystem, see src/subsystems/README.md.
class Subsystem {
  public:
    Subsystem()                            = default;
    Subsystem(const Subsystem&)            = delete;
    Subsystem& operator=(const Subsystem&) = delete;
    virtual ~Subsystem()                   = default;

    virtual void initialize() {}                        // once, at startup
    virtual void handleInput(const ControllerState&) {} // driver control: buttons to commands
    virtual void periodic() = 0;                        // every loop: carries out commands
};

// Every subsystem in the list in subsystem.cpp, in its order.
void initializeAll();                              // from initialize()
void handleInputAll(const ControllerState& input); // from opcontrol(), before runAll()
void runAll();                                     // once per loop

} // namespace subsystems
