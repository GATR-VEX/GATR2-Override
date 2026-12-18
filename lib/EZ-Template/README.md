# EZ-Template

EZ-Template 3.2.2 drive code, as source so it can take its pose from
[locaGATR](../locaGATR/README.md). From
[EZ-Robotics/EZ-Template](https://github.com/EZ-Robotics/EZ-Template) at tag
v3.2.2 (de32291), under the [MPL 2.0](LICENSE.md): changed files stay MPL 2.0.

`include/EZ-Template` and `src/EZ-Template` are upstream's. `include/okapi/api/units`
is the header-only units code EZ-Template uses for `_in` and `_deg`, from the
same release. Docs: [ez-robotics.github.io/EZ-Template](https://ez-robotics.github.io/EZ-Template/).

## Changes

Every change is marked `GATR2` in a comment. The import commit has upstream's
files untouched, so `git diff` against it shows them all.

- **Pose from outside**: `Drive::odom_external_set(get, set)`. Once set,
  `drive_imu_get()` returns the external theta, the odometry task copies the
  external pose instead of computing its own, and every pose or heading set
  (`odom_xyt_set`, `drive_imu_reset`, ...) goes through `set`.
  `drive_imu_calibrate()` does nothing, so it never resets an IMU the pose
  source uses. The robot program wires it to the localizer in
  `brain/src/chassis.cpp`.
- **No liblvgl**: this project has no liblvgl, so the `pros::lcd` calls are
  unresolved weak symbols. `ez::util::lcd_available()` guards each one; without
  it the auton selector and PID tuner screens show nothing.
- **Includes**: `sdcard.cpp` includes its headers as `EZ-Template/...`, and
  `liblvgl/llemu.hpp` became `pros/llemu.hpp`.

## Frames

EZ-Template: x right, y forward at theta 0, theta in degrees clockwise and
not wrapped. The localizer's field frame: x toward the far alliance, y left,
heading counterclockwise in [0, 360). `brain/src/chassis.cpp` converts:
EZ x = -field y, EZ y = field x, EZ theta = -field heading, unwrapped.
