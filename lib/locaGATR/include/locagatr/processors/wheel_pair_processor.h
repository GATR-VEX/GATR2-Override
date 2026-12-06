// wheel_pair_processor.h
// Yaw from two forward tracking wheels, measurement "wheel pair". Runs after
// TrackingWheelProcessor.

#pragma once
#include "locagatr/processors/processor.h"
#include "locagatr/robot.h"

namespace locagatr
{

class WheelPairProcessor : public Processor {
  public:
    struct Config {
        TrackingWheel left;
        TrackingWheel right;
    };

    explicit WheelPairProcessor(const Config& config) : config_(config) {}

    const char* name() const override { return "wheel pair"; }
    bool        begin() override;
    void        process(const SensorMap& sensors, MotionMap& motion) override;

  private:
    Config config_;
};

} // namespace locagatr
