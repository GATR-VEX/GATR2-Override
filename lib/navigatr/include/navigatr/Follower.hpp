#pragma once

#include "controller/Controllers.hpp"
#include "controller/MotionConstraints.hpp"
#include "controller/HeadingProfile.hpp"
#include "geometry/Pose2d.hpp"

namespace navigatr {
	enum class FollowerState {
		IDLE,
		FOLLOWING,
		FINISHED,
		CANCELED,
		TIMED_OUT,
		ERROR
	};

	struct FollowerConfiguration {
		HandoffConfiguration configuration;
		ControllerGains gains;
		MotionConstraints constraints;
		double rotation_tolerence = 2.0 * rotation2d::PI / 180.0;
		double linear_velocity_tolerence = 1.0;
		double angular_velocity_tolerence = 0.1;
		double settling_time = 0.1;
		double timeout = 15.0;
		double max_period = 0.1;
	};

	struct Follower {
		Trajectory trajectory;
		TrajectoryTracker tracker;
		HeadingProfile headings;
		FollowerConfiguration configuration;
		FollowerState state = FollowerState::IDLE;
		ChassisVelocities previous_velocities;
		Rotation2d target_rotation;
		double heading_distance = 0.0;
		double elapsed_time = 0.0;
		double settled_time = 0.0;
		double corner_speed_limit = 0.0;
	};

	namespace follower {
		bool start(Follower &follower, const Trajectory &trajectory, const Pose2d &pose, const ChassisVelocities &measured_robot_velocities, const FollowerConfiguration &configuration = {}, const std::vector<HeadingTarget> &heading_targets = {});
		bool is_finished(const Follower &follower);

		ChassisVelocities update(Follower &follower, const Pose2d &pose, const ChassisVelocities &measured_robot_velocities, double period);

		void cancel(Follower &follower);
	}
}
