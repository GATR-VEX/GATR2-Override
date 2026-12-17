#pragma once

#include "commands/subsystem.h"
#include "pros/motor_group.hpp"

class Drivetrain: public Subsystem {
	private:
		pros::MotorGroup front_left;
		pros::MotorGroup front_right;
		pros::MotorGroup back_left;
		pros::MotorGroup back_right;

		// Heading from the localizer, less heading_offset. rad counterclockwise.
		double heading = 0.0;
		double heading_offset = 0.0;
		double angular_velocity = 0.0;

		double front_left_velocity = 0.0;
        double front_right_velocity = 0.0;
        double back_left_velocity = 0.0;
        double back_right_velocity = 0.0;

        double front_left_position = 0.0;
        double front_right_position = 0.0;
        double back_left_position = 0.0;
        double back_right_position = 0.0;

        void setVoltage(double fl, double fr, double bl, double br);
        void driveFieldRelative(double x, double y, double omega);
        void resetHeading();

	public:
		Drivetrain();

		// Robot frame: x forward, y left, omega counterclockwise. Each -1..1.
		void driveRobotRelative(double x, double y, double omega);
		void stop();

		void periodic() override;
        void periodicAfterScheduler() override;

        double getHeading() const;
        double getAngularVelocity() const;

        CommandPtr teleopDrive(std::function<double()> x, std::function<double()> y, std::function<double()> omega, std::function<bool()> field_relative);
        CommandPtr zeroHeading();

};
