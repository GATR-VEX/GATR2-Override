// pipeline.cpp
// The localization loop.

#include "locagatr/pipeline.h"

#include <cmath>

namespace locagatr
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

// Begins every entry, in order. False at the first that fails.
template <typename T>
bool beginAll(const std::vector<T*>& list) {
    for (auto* entry : list) {
        if (entry == nullptr || !entry->begin()) {
            return false;
        }
    }
    return true;
}

} // namespace

Pipeline::Pipeline(const Config& config) : config_(config) {}

Pipeline::~Pipeline() = default;

bool Pipeline::begin() {
    if (!beginAll(config_.sources) || !beginAll(config_.processors)) {
        return false;
    }
    if (config_.estimator == nullptr || !config_.estimator->begin()) {
        return false;
    }
    setPose(config_.start_pose);
    return true;
}

const Tick& Pipeline::tick(uint64_t now_us) {
    auto& t    = tick_;
    t.sensors  = SensorMap{};
    t.estimate = Estimate{};
    t.motion.clear();

    // 1. Acquisition.
    for (auto* source : config_.sources) {
        source->read(t.sensors);
    }
    // 2. Processing.
    for (auto* processor : config_.processors) {
        processor->process(t.sensors, t.motion);
    }
    // 3. Estimation.
    t.estimate = config_.estimator->update(t.motion, t.sensors);
    t.velocity = velocityTo(t.estimate.pose, now_us);
    return t;
}

// The change since the last tick, turned into the robot frame by the heading
// halfway through it.
Velocity Pipeline::velocityTo(const Pose& pose, uint64_t now_us) {
    Velocity v;
    if (last_us_ && now_us > *last_us_) {
        const double dt   = (now_us - *last_us_) / 1e6;
        const double turn = std::remainder(pose.heading - last_pose_.heading, 360.0);
        const double mid  = (last_pose_.heading + turn / 2) * kPi / 180.0;
        const double dx   = pose.x - last_pose_.x;
        const double dy   = pose.y - last_pose_.y;
        v.forward         = (dx * std::cos(mid) + dy * std::sin(mid)) / dt;
        v.left            = (-dx * std::sin(mid) + dy * std::cos(mid)) / dt;
        v.turn            = turn / dt;
    }
    last_us_   = now_us;
    last_pose_ = pose;
    return v;
}

void Pipeline::setPose(const Pose& pose) {
    last_us_.reset();
    if (config_.estimator != nullptr) {
        config_.estimator->setPose(pose);
    }
}

} // namespace locagatr
