// motor_encoder_source.h
// Drive motor positions from raw encoder counts, by port. Source in pros/.

#pragma once
#include <cstdint>
#include <vector>

#include "locagatr/robot.h"
#include "locagatr/sources/source.h"

namespace locagatr
{

class MotorEncoderSource : public Source {
  public:
    struct Config {
        DriveMotors drive;
    };

    explicit MotorEncoderSource(const Config& config) : config_(config) {}

    const char* name() const override { return "motor encoders"; }
    bool        begin() override;
    void        read(SensorMap& sensors) override;

  private:
    Config               config_;
    std::vector<uint8_t> ports_;
};

} // namespace locagatr
