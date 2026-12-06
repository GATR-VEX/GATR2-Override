// pipeline.h
// The localization loop. The Localizer task calls tick() rate_hz times a
// second (localizer.cpp). Portable.
//
//   Tick Pipeline::tick(now_us) {
//       for (Source* s : sources_)       s->read(t.sensors);              // 1. acquisition
//       for (Processor* p : processors_) p->process(t.sensors, t.motion); // 2. processing
//       t.estimate = estimator_->update(t.motion, t.sensors);             // 3. estimation
//   }
//
// Stages: sources/source.h, processors/processor.h, estimators/estimator.h.
// What runs in each: Config.

#pragma once
#include <cstdint>
#include <optional>

#include "locagatr/config.h"
#include "locagatr/estimators/estimator.h"
#include "locagatr/processors/processor.h"
#include "locagatr/sources/source.h"

namespace locagatr
{

struct Tick {
    SensorMap sensors;
    MotionMap motion;
    Estimate  estimate;
};

class Pipeline {
  public:
    explicit Pipeline(const Config& config);
    ~Pipeline();
    Pipeline(const Pipeline&)            = delete;
    Pipeline& operator=(const Pipeline&) = delete;

    // Begins everything in Config, in order. False at the first that fails:
    // then do not tick.
    bool begin();

    Tick tick(uint64_t now_us);

    void setPose(const Pose& pose);

  private:
    Config                  config_;
    Pose                    held_; // the pose with no estimator
    std::optional<uint64_t> previous_us_;
};

} // namespace locagatr
