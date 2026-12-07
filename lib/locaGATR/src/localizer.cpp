// localizer.cpp
// PROS only.

#include "locagatr/localizer.h"

#include <algorithm>
#include <mutex>
#include <utility>

#include "locagatr/report.h"

namespace locagatr
{

namespace
{

constexpr char kTaskName[] = "locagatr";

} // namespace

Localizer::Localizer(const Config& config) : config_(config), pipeline_(config) {
    latest_.estimate.pose = config.start_pose; // until the first tick
}

bool Localizer::start() {
    if (started_) {
        return task_running_;
    }
    started_ = true;

    if (!pipeline_.begin()) { // sets the start pose too
        return false;
    }
    task_running_ = pros::c::task_create(&Localizer::taskEntry, this, TASK_PRIORITY_DEFAULT + 1,
                                         TASK_STACK_DEPTH_DEFAULT, kTaskName) != nullptr;
    return task_running_;
}

Pose Localizer::getPose() const {
    std::lock_guard lock(mutex_);
    return latest_.estimate.pose;
}

double Localizer::getX() const { return getPose().x; }
double Localizer::getY() const { return getPose().y; }
double Localizer::getHeading() const { return getPose().heading; }
double Localizer::getPitch() const { return getPose().pitch; }
double Localizer::getRoll() const { return getPose().roll; }

Velocity Localizer::getVelocity() const {
    std::lock_guard lock(mutex_);
    return latest_.velocity;
}

void Localizer::setPose(const Pose& pose) {
    uint32_t ticket = 0;
    {
        std::lock_guard lock(mutex_);
        pose_request_ = pose;
        ticket        = ++poses_requested_;
    }
    if (!task_running_) {
        return; // the task takes it when it starts
    }
    const uint32_t deadline = pros::millis() + 4 * 1000 / std::max<uint32_t>(1, config_.rate_hz) + 5;
    while (static_cast<int32_t>(deadline - pros::millis()) > 0) {
        {
            std::lock_guard lock(mutex_);
            if (poses_applied_ >= ticket) {
                return;
            }
        }
        pros::delay(1);
    }
}

void Localizer::setPose(double x, double y, double heading) {
    Pose pose;
    pose.x       = x;
    pose.y       = y;
    pose.heading = heading;
    setPose(pose);
}

Status Localizer::getStatus() const {
    std::lock_guard lock(mutex_);
    return latest_;
}

std::string Localizer::describe() const {
    const auto text = locagatr::describe(config_, getStatus());
    return task_running_ ? text : "localizer did not start\n" + text;
}

void Localizer::run() {
    const uint32_t period_ms = std::max<uint32_t>(1, 1000 / std::max<uint32_t>(1, config_.rate_hz));
    uint32_t       ticks     = 0;
    uint32_t       overruns  = 0;

    uint32_t next = pros::millis();
    while (true) {
        std::optional<Pose> request;
        uint32_t            requested = 0;
        {
            std::lock_guard lock(mutex_);
            request   = std::exchange(pose_request_, std::nullopt);
            requested = poses_requested_;
        }
        if (request) {
            pipeline_.setPose(*request);
        }

        const auto& tick = pipeline_.tick(pros::micros());
        ++ticks;
        if (pros::millis() - next > period_ms) {
            ++overruns;
        }

        {
            std::lock_guard lock(mutex_);
            latest_.sensors  = tick.sensors;
            latest_.motion   = tick.motion;
            latest_.estimate = tick.estimate;
            latest_.velocity = tick.velocity;
            latest_.ticks    = ticks;
            latest_.overruns = overruns;
            poses_applied_   = requested;
        }

        pros::c::task_delay_until(&next, period_ms);
    }
}

} // namespace locagatr
