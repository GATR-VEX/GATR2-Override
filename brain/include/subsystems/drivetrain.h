#pragma once

#include <vector>

#include "commands/subsystem.h"
#include "pros/motor_group.hpp"

// Pure pursuit, for Drivetrain::followPath. Field frame, inches and degrees,
// pose from the localizer.
namespace pursuit {

struct Point {
    double x = 0; // in
    double y = 0; // in
};

using Path = std::vector<Point>; // in order, from wherever the robot is

struct Settings {
    double lookahead         = 12;   // in
    double max_speed         = 0.6;  // drive output, 0..1
    double min_speed         = 0.12; // drive output, until within end_tolerance
    double turn_gain         = 0.02; // drive output per deg of heading error
    double end_tolerance     = 1;    // in
    double heading_tolerance = 2;    // deg
};

} // namespace pursuit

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
        void driveRobotRelative(double x, double y, double omega);
        void driveFieldRelative(double x, double y, double omega);
        void stop();
        void resetHeading();

        // Heading hold in driver control, see holdHeading().
        double   held_heading = 0.0; // rad, like heading
        bool     holding      = false;
        uint32_t released_at  = 0;   // ms, when the turn stick was let go
        double   holdHeading(double omega, bool translating);

        class FollowPath;

	public:
		Drivetrain();

		void periodic() override;
        void periodicAfterScheduler() override;

        double getHeading() const;
        double getAngularVelocity() const;

        // hold_heading: with the turn stick centred, keep the heading while driving.
        CommandPtr teleopDrive(std::function<double()> x, std::function<double()> y, std::function<double()> omega, std::function<bool()> field_relative, std::function<bool()> hold_heading);
        CommandPtr zeroHeading();

        // Drives through the path and stops on its last point, facing heading (deg).
        CommandPtr followPath(pursuit::Path path, double heading, pursuit::Settings settings = {});

};
