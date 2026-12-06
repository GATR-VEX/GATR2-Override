// imu_processor.h
// IMU sample to one measurement: yaw, pitch, roll.

#pragma once
#include <cstring>

#include "locagatr/processors/processor.h"

namespace locagatr
{

class ImuProcessor : public Processor {
  public:
    struct Config {
        const char* name = ""; // the measurement's name, e.g. "VEX_IMU"
    };

    explicit ImuProcessor(const Config& config) : config_(config) {}

    const char* name() const override { return "IMU"; }

    bool begin() override { return config_.name != nullptr && std::strlen(config_.name) > 0; }

    void process(const SensorMap& sensors, MotionMap& motion) override {
        if (!sensors.imu) {
            return;
        }
        if (Measurement* m = motion.add(config_.name)) {
            m->yaw   = sensors.imu->rotation;
            m->pitch = sensors.imu->pitch;
            m->roll  = sensors.imu->roll;
        }
    }

  private:
    Config config_;
};

} // namespace locagatr
