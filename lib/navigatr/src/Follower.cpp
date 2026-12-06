#include "navigatr/Follower.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace navigatr::follower {
	namespace {
		bool positive(double value) {
			return std::isfinite(value) && value > 0.0;
		}

		bool finite(const ChassisVelocities &velocities) {
			return std::isfinite(velocities.vx) && std::isfinite(velocities.vy) && std::isfinite(velocities.omega);
		}

		bool finite(const Pose2d &pose) {
			return std::isfinite(pose.translation.x) && std::isfinite(pose.translation.y) && std::isfinite(pose.rotation.radians);
		}

		bool valid_configuration(const FollowerConfiguration &c) {
			return positive(c.configuration.radius) &&
				positive(c.configuration.position_tolerence) &&
				positive(c.gains.cross_track_kp) &&
				positive(c.gains.rotation_kp) &&
				positive(c.gains.translation_kp) &&
				positive(c.constraints.corner_transition_distance) &&
				positive(c.constraints.max_angular_acceleration) &&
				positive(c.constraints.max_angular_velocity) &&
				positive(c.constraints.max_linear_acceleration) &&
				positive(c.constraints.max_linear_velocity) &&
				positive(c.linear_velocity_tolerence) &&
				positive(c.angular_velocity_tolerence) &&
				positive(c.rotation_tolerence) &&
				positive(c.max_period) &&
				positive(c.settling_time);
		}

		bool valid_trajectory(const Trajectory &trajectory) {
			if (trajectory.segments.empty() || trajectory.cumulative_distances.size() != trajectory.segments.size() + 1 || trajectory.cumulative_distances.front() != 0.0) {
				return false;
			}

			for (std::size_t i = 0; i < trajectory.segments.size() + 1; ++i) {
				const double length = line_segment::length(trajectory.segments[i]);
				const double stored_length = trajectory.cumulative_distances[i + 1] - trajectory.cumulative_distances[i];

				if (!positive(stored_length) || !std::isfinite(length) || length < 1e-9 || std::abs(stored_length - length) > 1e-6 * std::max(1.0, length)) {
					return false;
				}

				if (i > 0 && translation2d::distance(trajectory.segments[i - 1].end, trajectory.segments[i].start) > 1e-9) {
					return false;
				}
			}

			return true;
		}

		ChassisVelocities stop(Follower &follower, FollowerState state) {
			follower.state = state;
			follower.previous_velocities = {};

			return {};
		}

		bool stationary(const ChassisVelocities &velocities, const FollowerConfiguration &configuration) {
			return chassis_velocities::linear_speed(velocities) <= configuration.linear_velocity_tolerence && std::abs(velocities.omega) <= configuration.angular_velocity_tolerence;
		}

		double heading_progress(const Follower &follower, const Translation2d &position) {
			const std::size_t i = follower.tracker.segment_index;
			double progress = follower.tracker.distance_along;

			if (i > 0) {
				const LineSegment &previous = follower.trajectory.segments[i - 1];
				const LineSegment &current = follower.trajectory.segments[i];
				const double previous_error = translation2d::distance(position, line_segment::closest_point(previous, position));
				const double current_error = translation2d::distance(position, line_segment::closest_point(current, position));

				if (previous_error < current_error) {
					const double t = std::clamp(line_segment::projection_fraction(previous, position), 0.0, 1.0);
					progress = follower.trajectory.cumulative_distances[i + 1] + t * line_segment::length(previous);
				}
			}

			return std::max(follower.heading_distance, progress);
		}
	}

	bool start(Follower &follower, const Trajectory &trajectory, const Pose2d &pose, const ChassisVelocities &measured_robot_velocities, const FollowerConfiguration &configuration, const std::vector<HeadingTarget> &heading_targets) {
		Follower result;

		if (!valid_configuration(configuration) || !valid_trajectory(trajectory) || !finite(pose) || !finite(measured_robot_velocities) || heading_profile::build(result.headings, heading_targets, pose.rotation, trajectory::length(trajectory))) {
			stop(follower, FollowerState::ERROR);
			return false;
		}

		result.trajectory = trajectory;
		result.configuration = configuration;

		result.previous_velocities = chassis_velocities::robot_to_field(measured_robot_velocities, pose.rotation);

		if (!finite(result.previous_velocities)) {
			stop(follower, FollowerState::ERROR);
			return false;
		}

		result.target_rotation = heading_profile::sample(result.headings, 0.0);
		result.state = FollowerState::FOLLOWING;

		follower = std::move(result);
		return true;
	}

	ChassisVelocities update(Follower &follower, const Pose2d &pose, const ChassisVelocities &measured_robot_velocities, double period) {
		if (follower.state != FollowerState::FOLLOWING) {
			return {};
		}

		const FollowerConfiguration &c = follower.configuration;

		if (!positive(period) || period > c.max_period || !finite(pose) || !finite(measured_robot_velocities)) {
			return stop(follower, FollowerState::ERROR);
		}

		follower.elapsed_time += period;

		if (follower.elapsed_time >= c.timeout) {
			return stop(follower, FollowerState::TIMED_OUT);
		}

		if (!trajectory_tracker::update(follower.tracker, follower.trajectory, pose.translation, c.configuration)) {
			return stop(follower, FollowerState::ERROR);
		}

		const std::size_t i = follower.tracker.segment_index;
    	const LineSegment &segment = follower.trajectory.segments[i];
    	const bool final_segment = i + 1 == follower.trajectory.segments.size();

    	follower.heading_distance = follower.tracker.at_end ? trajectory::length(follower.trajectory) : heading_progress(follower, pose.translation);
    	follower.target_rotation = heading_profile::sample(follower.headings, follower.heading_distance);

    	const double heading_error = rotation2d::difference(pose.rotation, follower.target_rotation).radians;
    	const bool heading_reached = std::abs(heading_error) <= c.rotation_tolerence;
    	const Vector translation = controller::translation(segment, follower.tracker, c.configuration, c.gains.translation_kp, c.constraints.max_linear_velocity, final_segment);
    	const Vector correction = controller::cross_track(segment, follower.tracker.cross_track_error, c.gains.cross_track_kp);

		Vector linear = vector::add(translation, correction);
    	double omega = controller::rotation(pose.rotation, follower.target_rotation, c.gains.rotation_kp);

    
    	if (follower.tracker.at_end) {
        	linear = {};

        	if (heading_reached) {
            	omega = 0.0;
        	}
    	}

    	MotionConstraints active = c.constraints;

    	follower.corner_speed_limit = motion_constraints::corner_velocity_limit(follower.trajectory, follower.tracker, c.configuration, c.constraints);
    	active.max_linear_velocity = follower.corner_speed_limit;

    	const double braking_distance = final_segment ? follower.tracker.distance_to_target : follower.tracker.remaining_distance;
    	const ChassisVelocities desired = motion_constraints::limit_velocity({linear.x, linear.y, omega}, active, braking_distance);
    	const ChassisAccelerations acceleration = chassis_accelerations::from_velocities(follower.previous_velocities, desired, period);
    	const ChassisAccelerations limited_acceleration = motion_constraints::limit_acceleration(acceleration, active);

    	follower.previous_velocities = chassis_accelerations::integrate(follower.previous_velocities, limited_acceleration, period);

    	const ChassisVelocities command = chassis_velocities::field_to_robot(follower.previous_velocities, pose.rotation);

    	if (!finite(command)) {
       		return stop(follower, FollowerState::ERROR);
    	}

    	if (follower.tracker.at_end && heading_reached && stationary(measured_robot_velocities, c) && stationary(command, c)) {
        	follower.settled_time += period;
    	} else {
        	follower.settled_time = 0.0;
    	}

    	if (follower.settled_time >= c.settling_time) {
        	return stop(follower, FollowerState::FINISHED);
    	}

    	return command;
	}

	void cancel(Follower &follower) {
		if (follower.state == FollowerState::FOLLOWING) {
			stop(follower, FollowerState::CANCELED);
		}
	}

	bool is_finished(const Follower &follower) {
		return follower.state == FollowerState::FINISHED;
	}
}
