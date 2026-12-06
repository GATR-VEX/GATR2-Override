// pipeline.cpp
// The localization loop.

#include "locagatr/pipeline.h"

namespace locagatr
{

namespace
{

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
    t.motion.clear();
    t.estimate = Estimate{};

    t.sensors.time_us = now_us;
    t.sensors.dt      = previous_us_ ? (now_us - *previous_us_) / 1e6 : 0.0;
    previous_us_      = now_us;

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
    return t;
}

void Pipeline::setPose(const Pose& pose) {
    if (config_.estimator != nullptr) {
        config_.estimator->setPose(pose);
    }
}

} // namespace locagatr
