// imu_processor.h
// IMU sample to one measurement: yaw, pitch, roll.

#pragma once
#include <cstring>
#include <optional>

#include "locagatr/processors/processor.h"

namespace locagatr
{

class ImuProcessor : public Processor {
  public:
    struct Config {
        const char* name            = "";  // the measurement's name, e.g. "VEX_IMU"
        double      yaw_scale_left  = 1.0; // true turn / turn the IMU reads, counterclockwise
        double      yaw_scale_right = 1.0; // the same, clockwise
    };

    explicit ImuProcessor(const Config& config) : config_(config) {}

    const char* name() const override { return "IMU"; }

    bool begin() override { return config_.name != nullptr && std::strlen(config_.name) > 0; }

    void process(const SensorMap& sensors, MotionMap& motion) override {
        if (!sensors.imu) {
            return;
        }
        // Each change scaled by its direction's factor.
        const double rotation = sensors.imu->rotation;
        if (last_rotation_) {
            const double change = rotation - *last_rotation_;
            yaw_ += change * (change >= 0 ? config_.yaw_scale_left : config_.yaw_scale_right);
        } else {
            yaw_ = rotation;
        }
        last_rotation_ = rotation;

        auto& m = motion.add(config_.name);
        m.yaw   = yaw_;
        m.pitch = sensors.imu->pitch;
        m.roll  = sensors.imu->roll;
    }

  private:
    Config                config_;
    std::optional<double> last_rotation_; // deg, as the IMU read it
    double                yaw_ = 0;       // deg counterclockwise, scaled
};

} // namespace locagatr
