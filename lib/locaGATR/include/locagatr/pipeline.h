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
    Velocity  velocity; // from the change in pose since the last tick
};

// The last tick, as the Localizer publishes it.
struct Status {
    SensorMap sensors;      // raw readings
    MotionMap motion;       // every measurement
    Estimate  estimate;     // the published pose
    Velocity  velocity;     // robot frame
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

    // now_us: when it runs, for the velocity. Valid until the next tick().
    const Tick& tick(uint64_t now_us);

    // The next tick reads no velocity from the jump.
    void setPose(const Pose& pose);

  private:
    Velocity velocityTo(const Pose& pose, uint64_t now_us);

    Config                  config_;
    Tick                    tick_; // reused, so a tick does not allocate
    std::optional<uint64_t> last_us_;
    Pose                    last_pose_;
};

} // namespace locagatr
