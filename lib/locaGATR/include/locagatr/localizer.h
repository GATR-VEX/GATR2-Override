#pragma once
#include <cstdint>
#include <optional>
#include <string>

#include "locagatr/config.h"
#include "locagatr/pipeline.h"
#include "pros/rtos.hpp"

namespace locagatr
{

// Everything public is safe from any task.
class Localizer {
  public:
    explicit Localizer(const Config& config);
    Localizer(const Localizer&)            = delete;
    Localizer& operator=(const Localizer&) = delete;

    // From initialize(). Blocks while the IMU calibrates. False if anything
    // failed to begin; then nothing runs.
    bool start();

    Pose   getPose() const;
    double getX() const;       // in
    double getY() const;       // in
    double getHeading() const; // deg counterclockwise from +x, [0, 360)
    double getPitch() const;   // deg
    double getRoll() const;    // deg

    // Robot frame, from the change in pose each tick. navigatr takes it as
    // {forward, left, turn in rad/s}.
    Velocity getVelocity() const;

    // Waits about one tick, until getPose() returns it. Pitch and roll are not set.
    void setPose(const Pose& pose);
    void setPose(double x, double y, double heading);

    Status getStatus() const;

    // Status as text for the Brain screen, see report.h. Starts with "localizer
    // did not start" when it is not running.
    std::string describe() const;

  private:
    static void taskEntry(void* self) { static_cast<Localizer*>(self)->run(); }
    void        run();

    Config   config_;
    Pipeline pipeline_;

    // Shared with the task, under mutex_.
    mutable pros::Mutex mutex_;
    Status              latest_;
    std::optional<Pose> pose_request_;
    uint32_t            poses_requested_ = 0;
    uint32_t            poses_applied_   = 0; // published in latest_

    // Set once, by start() in initialize(), before anything else runs.
    bool started_      = false;
    bool task_running_ = false;
};

} // namespace locagatr
