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

// The last tick, as the Localizer publishes it.
struct Status {
    SensorMap sensors;      // raw readings
    MotionMap motion;       // every measurement
    Estimate  estimate;     // the published pose
    uint32_t  ticks    = 0;
    uint32_t  overruns = 0; // ticks that took longer than 1 / rate_hz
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

    // Valid until the next tick().
    const Tick& tick(uint64_t now_us);

    void setPose(const Pose& pose);

  private:
    Config                  config_;
    Tick                    tick_; // reused, so a tick does not allocate
    std::optional<uint64_t> previous_us_;
};

} // namespace locagatr
