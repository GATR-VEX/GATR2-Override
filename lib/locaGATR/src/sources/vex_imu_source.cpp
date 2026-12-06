// vex_imu_source.cpp
// PROS only.

#include "locagatr/sources/vex_imu_source.h"

#include <cmath>

#include "pros/error.h"
#include "pros/imu.h"

namespace locagatr
{

bool VexImuSource::begin() {
    const uint8_t port = config_.port;
    return port >= 1 && port <= 21 && pros::c::imu_reset_blocking(port) != PROS_ERR;
}

void VexImuSource::read(SensorMap& sensors) {
    // PROS_ERR_F (infinity) on failure or while calibrating.
    const auto rotation = pros::c::imu_get_rotation(config_.port);
    const auto pitch    = pros::c::imu_get_pitch(config_.port);
    const auto roll     = pros::c::imu_get_roll(config_.port);
    if (!std::isfinite(rotation) || !std::isfinite(pitch) || !std::isfinite(roll)) {
        return;
    }
    ImuSample s;
    s.rotation  = -rotation; // PROS rotation is clockwise
    s.pitch     = pitch;
    s.roll      = roll;
    sensors.imu = s;
}

} // namespace locagatr
