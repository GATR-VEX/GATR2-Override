// tracking_wheel_processor.h
// Encoder counts to inches, one measurement per tracking wheel, under its
// name. Totals carry on across a board restart.

#pragma once
#include <cstdint>
#include <vector>

#include "locagatr/processors/processor.h"

namespace locagatr
{

enum class Axis : uint8_t {
    kForward,  // rolls when the robot drives forward
    kSideways, // rolls when the robot strafes left
};

// One tracking wheel. Inches.
struct TrackingWheel {
    const char* name           = ""; // its measurement's name
    uint8_t     port           = 0;  // control board connector, 0 = TW0
    Axis        axis           = Axis::kForward;
    double      counts_per_rev = 0;  // decoded counts per wheel turn
    double      diameter       = 0;
    int         direction      = 1;  // -1 if it counts down driving forward or strafing left
    double      offset         = 0;  // forward wheels: left of center. Sideways: ahead of center
};

class TrackingWheelProcessor : public Processor {
  public:
    struct Config {
        std::vector<TrackingWheel> wheels;
    };

    explicit TrackingWheelProcessor(const Config& config) : config_(config) {}

    const char* name() const override { return "tracking wheels"; }
    bool        begin() override;
    void        process(const SensorMap& sensors, MotionMap& motion) override;

  private:
    struct Wheel {
        TrackingWheel config;
        double        base       = 0;     // in, added to the rolled count
        double        last_total = 0;     // in
        bool          rebase     = false; // restarted, no count since
    };

    Config             config_;
    std::vector<Wheel> wheels_;
};

} // namespace locagatr
