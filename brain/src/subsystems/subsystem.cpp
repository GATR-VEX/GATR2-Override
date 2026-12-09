#include "subsystems/subsystem.h"

#include "subsystems/elevator_subsystem.h"

namespace subsystems
{

// Every subsystem, with its ports and settings.
ElevatorSubsystem elevator({
    .left_ports  = {12, -11},
    .right_ports = {-8, 3},
});

namespace
{

// Run order. The elevator joins once the old elevator code is gone: both
// drive the same motors.
const std::vector<Subsystem*> kSubsystems{
    // &elevator,
};

} // namespace

ControllerState readController(pros::Controller& controller, const ControllerState& last) {
    const auto button = [&](pros::controller_digital_e_t id, const Button& before) {
        const bool held = controller.get_digital(id);
        return Button{.held = held, .pressed = held && !before.held};
    };

    ControllerState now;
    now.left_x  = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);
    now.left_y  = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    now.right_x = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    now.right_y = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

    now.l1    = button(pros::E_CONTROLLER_DIGITAL_L1, last.l1);
    now.l2    = button(pros::E_CONTROLLER_DIGITAL_L2, last.l2);
    now.r1    = button(pros::E_CONTROLLER_DIGITAL_R1, last.r1);
    now.r2    = button(pros::E_CONTROLLER_DIGITAL_R2, last.r2);
    now.up    = button(pros::E_CONTROLLER_DIGITAL_UP, last.up);
    now.down  = button(pros::E_CONTROLLER_DIGITAL_DOWN, last.down);
    now.left  = button(pros::E_CONTROLLER_DIGITAL_LEFT, last.left);
    now.right = button(pros::E_CONTROLLER_DIGITAL_RIGHT, last.right);
    now.x     = button(pros::E_CONTROLLER_DIGITAL_X, last.x);
    now.b     = button(pros::E_CONTROLLER_DIGITAL_B, last.b);
    now.y     = button(pros::E_CONTROLLER_DIGITAL_Y, last.y);
    now.a     = button(pros::E_CONTROLLER_DIGITAL_A, last.a);
    return now;
}

void initializeAll() {
    for (auto* subsystem : kSubsystems) {
        subsystem->initialize();
    }
}

void handleInputAll(const ControllerState& input) {
    for (auto* subsystem : kSubsystems) {
        subsystem->handleInput(input);
    }
}

void runAll() {
    for (auto* subsystem : kSubsystems) {
        subsystem->periodic();
    }
}

} // namespace subsystems
