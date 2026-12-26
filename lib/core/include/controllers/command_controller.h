#pragma once

#include "pros/misc.hpp"
#include "commands/trigger.h"

class CommandController {
    private:
        pros::Controller controller;
        EventLoop* event_loop;

    public:
        explicit CommandController(
            pros::controller_id_e_t id = pros::E_CONTROLLER_MASTER,
            EventLoop* event_loop = Scheduler::getTeleopEventLoop()
        );

        Trigger button(pros::controller_digital_e_t button) const;

        Trigger a() const {
			return button(pros::E_CONTROLLER_DIGITAL_A); 
		}

        Trigger b() const {
			return button(pros::E_CONTROLLER_DIGITAL_B); 
		}

        Trigger x() const { 
			return button(pros::E_CONTROLLER_DIGITAL_X); 
		}

        Trigger y() const {
			return button(pros::E_CONTROLLER_DIGITAL_Y); 
		}

        Trigger l1() const {
			return button(pros::E_CONTROLLER_DIGITAL_L1); 
		}

        Trigger l2() const {
			return button(pros::E_CONTROLLER_DIGITAL_L2); 
		}

        Trigger r1() const {
			return button(pros::E_CONTROLLER_DIGITAL_R1);
		}

        Trigger r2() const {
			return button(pros::E_CONTROLLER_DIGITAL_R2);
		}

        Trigger up() const {
			return button(pros::E_CONTROLLER_DIGITAL_UP);
		}

        Trigger down() const {
			return button(pros::E_CONTROLLER_DIGITAL_DOWN);
		}

        Trigger left() const {
			return button(pros::E_CONTROLLER_DIGITAL_LEFT);
		}

        Trigger right() const {
			return button(pros::E_CONTROLLER_DIGITAL_RIGHT);
		}

        double getAxis(pros::controller_analog_e_t axis);

        double getLeftX() {
			return getAxis(pros::E_CONTROLLER_ANALOG_LEFT_X);
		}

        double getLeftY() {
			return getAxis(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		}

        double getRightX() {
			return getAxis(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		}

        double getRightY() {
			return getAxis(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
		}

        pros::Controller& getController();
};
