// pipeline.cpp
// The localization loop.

#include "locagatr/pipeline.h"

namespace locagatr
{

Tick Pipeline::tick(uint64_t now_us) {
    Tick t;
    t.sensors.time_us = now_us;
    t.sensors.dt      = previous_us_ ? (now_us - *previous_us_) / 1e6 : 0.0;
    previous_us_      = now_us;

    // 1. Acquisition.
    for (auto* source : sources_) {
        source->read(t.sensors);
    }
    // 2. Processing.
    for (auto* processor : processors_) {
        processor->process(t.sensors, t.motion);
    }
    // 3. Estimation. None: the pose holds.
    if (estimator_ != nullptr) {
        t.estimate = estimator_->update(t.motion, t.sensors);
    } else {
        t.estimate.pose = held_;
    }
    return t;
}

namespace
{

// Begins every entry of one list. Those that began run, in order.
template <typename T>
bool beginAll(const std::vector<T*>& list, std::vector<T*>& out) {
    out.clear();
    for (auto* entry : list) {
        if (entry != nullptr && entry->begin()) {
            out.push_back(entry);
        }
    }
    return out.size() == list.size();
}

} // namespace

Pipeline::Pipeline(const Config& config) : config_(config) {}

Pipeline::~Pipeline() = default;

bool Pipeline::begin() {
    const bool sources_ok    = beginAll(config_.sources, sources_);
    const bool processors_ok = beginAll(config_.processors, processors_);

    estimator_              = config_.estimator;
    const bool estimator_ok = estimator_ != nullptr && estimator_->begin();

    setPose(config_.start_pose);
    return sources_ok && processors_ok && estimator_ok;
}

void Pipeline::setPose(const Pose& pose) {
    held_ = pose;
    if (estimator_ != nullptr) {
        estimator_->setPose(pose);
    }
}

} // namespace locagatr
