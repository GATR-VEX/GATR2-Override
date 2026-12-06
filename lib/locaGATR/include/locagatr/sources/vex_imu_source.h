// vex_imu_source.h
// VEX Inertial Sensor. begin() calibrates, about 2 s, robot still. Source in
// pros/.

#pragma once
#include <cstdint>

#include "locagatr/sources/source.h"

namespace locagatr
{

class VexImuSource : public Source {
  public:
    struct Config {
        uint8_t port = 0; // Smart Port, 1..21
    };

    explicit VexImuSource(const Config& config) : config_(config) {}

    const char* name() const override { return "VEX IMU"; }
    bool        begin() override;
    void        read(SensorMap& sensors) override;

  private:
    Config config_;
};

} // namespace locagatr
