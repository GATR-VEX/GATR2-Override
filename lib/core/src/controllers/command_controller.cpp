#include "controllers/command_controller.h"

CommandController::CommandController(pros::controller_id_e_t id, EventLoop* event_loop) : controller(id), event_loop(event_loop) {}

Trigger CommandController::button(pros::controller_digital_e_t button) const {
    return Trigger(
        [controller = controller, button]() mutable {
            return controller.get_digital(button) == 1;
        },
        event_loop
    );
}

double CommandController::getAxis(pros::controller_analog_e_t axis) {
    const auto value = controller.get_analog(axis);

    if (value < -127 || value > 127) {
        return 0.0;
    }

    return static_cast<double>(value) / 127.0;
}

pros::Controller& CommandController::getController() {
    return controller;
}
