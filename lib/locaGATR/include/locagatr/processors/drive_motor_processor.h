// drive_motor_processor.h
// Drive motors to measurement "drive". Lateral only for mecanum, and it reads
// short: the rollers slip.

#pragma once
#include <array>
#include <vector>

#include "locagatr/processors/processor.h"
#include "locagatr/robot.h"

namespace locagatr
{

class DriveMotorProcessor : public Processor {
  public:
    struct Config {
        DriveMotors drive;
    };

    explicit DriveMotorProcessor(const Config& config) : config_(config) {}

    const char* name() const override { return "drive"; }
    bool        begin() override;
    void        process(const SensorMap& sensors, MotionMap& motion) override;

  private:
    enum Corner { kFrontLeft, kFrontRight, kBackLeft, kBackRight, kCorners };

    Config                                    config_;
    std::array<std::vector<int8_t>, kCorners> corners_;
    double                                    inches_per_degree_ = 0;
};

} // namespace locagatr
