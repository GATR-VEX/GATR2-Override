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

const Tick& Pipeline::tick() {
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
    return t;
}

void Pipeline::setPose(const Pose& pose) {
    if (config_.estimator != nullptr) {
        config_.estimator->setPose(pose);
    }
}

} // namespace locagatr
