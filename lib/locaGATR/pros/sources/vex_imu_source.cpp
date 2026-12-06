// vex_imu_source.cpp
// PROS only.

#include "locagatr/sources/vex_imu_source.h"

#include <cmath>

#include "pros/error.h"
#include "pros/imu.h"

namespace locagatr
{

namespace
{

bool finite(const pros::imu_raw_s& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

} // namespace

bool VexImuSource::begin() {
    const uint8_t port = config_.port;
    return port >= 1 && port <= 21 && pros::c::imu_reset_blocking(port) != PROS_ERR;
}

void VexImuSource::read(SensorMap& sensors) {
    // PROS_ERR_F (infinity) on failure or while calibrating.
    const double          rotation = pros::c::imu_get_rotation(config_.port);
    const double          pitch    = pros::c::imu_get_pitch(config_.port);
    const double          roll     = pros::c::imu_get_roll(config_.port);
    const pros::imu_raw_s gyro     = pros::c::imu_get_gyro_rate(config_.port);
    const pros::imu_raw_s accel    = pros::c::imu_get_accel(config_.port);
    if (!std::isfinite(rotation) || !std::isfinite(pitch) || !std::isfinite(roll) ||
        !finite(gyro) || !finite(accel)) {
        return;
    }
    ImuSample s;
    s.rotation  = -rotation; // PROS rotation is clockwise
    s.pitch     = pitch;
    s.roll      = roll;
    s.gyro      = Vector3{gyro.x, gyro.y, gyro.z};
    s.accel     = Vector3{accel.x, accel.y, accel.z};
    sensors.imu = s;
}

} // namespace locagatr
