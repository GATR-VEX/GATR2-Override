#include "subsystems/elevator.h"
#include "pros/abstract_motor.hpp"

namespace elevator {
	pros::MotorGroup motors({3, -8, -11, 12}, pros::MotorGears::blue, pros::MotorUnits::rotations);

	namespace {
		double cposition = 0.0;	
	}

	void set_position(double position) {
		cposition = position;	
	}

	void initialize() {
		motors.set_brake_mode(pros::MotorBrake::brake);
		motors.tare_position_all();
	}

	void periodic() {
		motors.move_absolute(cposition, 500);
	}
}
