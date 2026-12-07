#pragma once
#include <string>

#include "locagatr/config.h"
#include "locagatr/pipeline.h"

namespace locagatr
{

// Characters per line: the Brain screen in medium text.
constexpr int kReportWidth = 48;

// The state as text, one short line each, no wider than kReportWidth:
//
//   x 12.30  y 0.40  h 91.2
//   speed fwd 24.0  left 0.0  turn 5.2
//   odometry waiting for sideways_tracking_wheel
//   board streaming  412 frames  0 dropped
//   TW0 1234  TW1 87
//   imu 91.2  pitch 0.4  roll -0.1
//   forward_tracking_wheel fwd 12.00
//   VEX_IMU yaw 91.2 pitch 0.4 roll -0.1
//   412 ticks  0 overruns
std::string describe(const Config& config, const Status& status);

} // namespace locagatr
