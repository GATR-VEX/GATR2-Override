#include "localization.h"

#include "gatr2/robot.h"
#include "locagatr/estimators/odometry_estimator.h"
#include "locagatr/processors/drive_motor_processor.h"
#include "locagatr/processors/imu_processor.h"
#include "locagatr/processors/tracking_wheel_processor.h"
#include "locagatr/sources/control_board_source.h"
#include "locagatr/sources/motor_encoder_source.h"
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
const gatr2::TrackingWheel kForwardTrackingWheel{
    .name           = "forward_tracking_wheel",
    .port           = 0,
    .axis           = gatr2::Axis::kForward,
    .counts_per_rev = 2000,
    .diameter       = 1.89,
    .direction      = -1,
    .offset         = 6.73,
};

const gatr2::TrackingWheel kSidewaysTrackingWheel{
    .name           = "sideways_tracking_wheel",
    .port           = 1,
    .axis           = gatr2::Axis::kSideways,
    .counts_per_rev = 2000,
    .diameter       = 1.89,
    .direction      = 1,
    .offset         = -3.94,
};

// Drive motors.
const gatr2::DriveMotors kDriveMotors{
    .front_left     = {-1, 2},
    .front_right    = {5, -6},
    .back_left      = {3, -4},
    .back_right     = {-7, 8},
    .gear_ratio     = 1.0,
    .wheel_diameter = 4.0,
    .mecanum        = true,
};

// 1. Acquisition.
locagatr::VexImuSource       vex_imu({.port = 15});
locagatr::ControlBoardSource control_board({.port = 16});
locagatr::MotorEncoderSource motor_encoders({.drive = kDriveMotors});

// 2. Processing.
locagatr::TrackingWheelProcessor tracking_wheels({.wheels = {kForwardTrackingWheel, kSidewaysTrackingWheel}});
locagatr::ImuProcessor           imu({.name = "VEX_IMU"});
locagatr::DriveMotorProcessor    drive({.drive = kDriveMotors});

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
            {&vex_imu, true},
            {&control_board, true},
            {&motor_encoders, true},
        },
    .processors =
        {
            {&tracking_wheels, true},
            {&imu, true},
            {&drive, true}, // for comparison
        },

    .estimator = &odometry,
});
