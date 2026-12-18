// localization.cpp
// What is on the robot and what runs in the localizer. Inches.

#include "localization.h"

#include "locagatr/estimators/odometry_estimator.h"
#include "locagatr/processors/imu_processor.h"
#include "locagatr/processors/tracking_wheel_processor.h"
#include "locagatr/sources/control_board_source.h"
#include "locagatr/sources/vex_imu_source.h"

namespace
{

/*
 * Tracking wheels.
 * Not VEX tracking wheels. AS5047P magnetic encoders on the control board,
 * which streams the counts to the Brain.
 * port: control board connector, 0 = TW0, 1 = TW1. See GATR2-Electronics pcb/ControlBoard.
 * counts_per_rev: 500 PPR, x4 quadrature = 2000. 10 turns read 19996.
 * direction: 1 if the count goes up driving forward, or strafing left for a sideways wheel.
 */
const locagatr::TrackingWheel kForwardTrackingWheel{
    .name           = "forward_tracking_wheel",
    .port           = 1,
    .axis           = locagatr::Axis::kForward,
    .counts_per_rev = 2000,
    .diameter       = 2.5,
    .direction      = 1,
    .offset         = 6.73,
};

const locagatr::TrackingWheel kSidewaysTrackingWheel{
    .name           = "sideways_tracking_wheel",
    .port           = 0,
    .axis           = locagatr::Axis::kSideways,
    .counts_per_rev = 2000,
    .diameter       = 2.5,
    .direction      = 1,
    .offset         = -3.94,
};

// 1. Acquisition.
locagatr::VexImuSource       vex_imu({.port = 18});
locagatr::ControlBoardSource control_board({.port = 17});

// 2. Processing.
locagatr::TrackingWheelProcessor tracking_wheels({.wheels = {kForwardTrackingWheel, kSidewaysTrackingWheel}});
// Yaw scales: 10 turns left read 3604.76 deg, 10 turns right 3606.76.
locagatr::ImuProcessor imu({
    .name            = "VEX_IMU",
    .yaw_scale_left  = 3600.0 / 3604.76,
    .yaw_scale_right = 3600.0 / 3606.76,
});

// 3. Estimation.
locagatr::OdometryEstimator odometry({
    .forward = {"forward_tracking_wheel"},
    .lateral = {"sideways_tracking_wheel"},
    .heading = {"VEX_IMU"},
    .pitch   = {"VEX_IMU"},
    .roll    = {"VEX_IMU"},
});

} // namespace

locagatr::Localizer localizer({
    .rate_hz = 100,
    .sources =
        {
            &vex_imu,
            &control_board,
        },
    .processors =
        {
            &tracking_wheels,
            &imu,
        },

    .estimator = &odometry,
});
