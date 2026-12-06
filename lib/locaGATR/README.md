# locaGATR

The robot pose on the Brain, from one task. Inches and degrees.

```cpp
double x = localizer.getX();
locagatr::Pose p = localizer.getPose(); // x, y, heading, pitch, roll
```

Needs GATR2-Electronics next to this repo for the control board link
(`brain/locaGATR`).

## Setup

1. The PROS project `Makefile` (`brain/Makefile`):

   ```make
   GATR2_LIBS := locagatr
   GATR2_BRAIN_LIBS := locagatr
   ```

2. In `src/localization.cpp`: what is on the robot
   (`locagatr::TrackingWheel`), each source, processor and estimator with its
   own settings, then the Localizer:

   ```cpp
   const locagatr::TrackingWheel kForwardTrackingWheel{
       .name = "forward_tracking_wheel", .port = 0, .axis = locagatr::Axis::kForward,
       .counts_per_rev = 2000, .diameter = 1.89, .direction = -1, .offset = 6.73,
   };
   // kSidewaysTrackingWheel the same way

   locagatr::VexImuSource           vex_imu({.port = 15});
   locagatr::ControlBoardSource     control_board({.port = 16});
   locagatr::TrackingWheelProcessor tracking_wheels({.wheels = {kForwardTrackingWheel, kSidewaysTrackingWheel}});
   locagatr::ImuProcessor           imu({.name = "VEX_IMU"});
   locagatr::OdometryEstimator      odometry({
       .forward = {"forward_tracking_wheel"},
       .lateral = {"sideways_tracking_wheel"},
       .heading = {"VEX_IMU"},
   });

   locagatr::Localizer localizer({
       .sources    = {&vex_imu, &control_board},
       .processors = {&tracking_wheels, &imu},
       .estimator  = &odometry,
   });
   ```

3. In `initialize()`: `localizer.start();` The IMU calibrates for about 2 s,
   keep the robot still.

## Use

| Call | Returns |
|---|---|
| `getPose()` | x, y, heading, pitch, roll |
| `getX()`, `getY()` | Inches |
| `getHeading()` | Degrees counterclockwise from +x, 0 to 360 |
| `getPitch()`, `getRoll()` | Degrees |
| `getVelocity()` | Robot frame: forward and left in/s, turn deg/s counterclockwise |
| `setPose(x, y, heading)` | Sets the pose. Waits about one tick |
| `getStatus()` | Last tick: raw readings, measurements, estimate |
| `describe()` | The status as text, Brain screen sized |

Any task can call these. Field frame: +x right, +y up on the field diagram.
Robot frame: +x forward, +y left.

## Pipeline

Each tick, `rate_hz` times a second, the Localizer task
([localizer.cpp](src/localizer.cpp)) calls `Pipeline::tick()`
([pipeline.cpp](src/pipeline.cpp)):

```
1. acquisition  Source[]     -> SensorMap  counts, IMU sample
2. processing   Processor[]  -> MotionMap  named measurements, inches and degrees
3. estimation   Estimator    -> Estimate   the published pose
```

`Config` ([config.h](include/locagatr/config.h)) lists what runs in each
stage. Each source, processor and estimator takes its own `Config` when it is
made: a port, the wheels, the measurements to use. An estimator is required.

| Stage | Base | Implementations |
|---|---|---|
| Sources | [sources/source.h](include/locagatr/sources/source.h) | `VexImuSource`, `ControlBoardSource` |
| Processors | [processors/processor.h](include/locagatr/processors/processor.h) | `TrackingWheelProcessor`, `WheelPairProcessor`, `ImuProcessor` |
| Estimator | [estimators/estimator.h](include/locagatr/estimators/estimator.h) | `OdometryEstimator` |

Processors give measurements as totals since start, so a missed tick loses
nothing:

| Processor | Measurement |
|---|---|
| `TrackingWheelProcessor` | One per wheel, under its name: inches forward or lateral |
| `WheelPairProcessor` | `"wheel pair"`: yaw from two forward wheels |
| `ImuProcessor` | Its `name`, e.g. `"VEX_IMU"`: yaw, pitch, roll |

`OdometryEstimator` turns forward and lateral travel by the heading and adds it
to x and y. Each input is a list of measurements:

```cpp
locagatr::OdometryEstimator odometry({
    // weighted mean
    .forward = {{"left_forward_tracking_wheel", 0.75}, {"right_forward_tracking_wheel", 0.25}},
    .lateral = {"sideways_tracking_wheel"}, // no weights: equal shares
    .heading = {"VEX_IMU", "wheel pair"},   // first with a reading
    .pitch   = {"VEX_IMU"},                 // passed through
    .roll    = {"VEX_IMU"},                 // passed through
});
```

| Input | From the list |
|---|---|
| `forward`, `lateral` | Weighted mean. No weights: equal shares. Otherwise every one above 0, summing to 1 |
| `heading` | Turns by the change of the first one with a reading now and last tick, so a switch never jumps |
| `pitch`, `roll` | The first with a reading, copied to the pose |

## Status text

`describe()`, one line each, no wider than the Brain screen (48 characters).
main.cpp shows it there every 100 ms and prints it to the terminal at start.

```
x 12.30  y 0.40  h 91.2
speed fwd 24.0  left 0.0  turn 5.2
odometry waiting for sideways_tracking_wheel
board streaming  412 frames  0 dropped
TW0 1234  TW1 87
imu 91.2  pitch 0.4  roll -0.1
forward_tracking_wheel fwd 12.00
VEX_IMU yaw 91.2 pitch 0.4 roll -0.1
412 ticks  0 overruns
```

## Faults

| Fault | Result |
|---|---|
| Anything fails to begin | `start()` returns false, nothing runs. `begin()` stops at the first failure |
| Board frames lost | Nothing lost, caught up on the next frame; counted in `dropped` |
| Board port fails to open | Retried about every 0.5 s; the report says `board no port` |
| Board restarts | Totals carry on; motion during the restart is lost |
| Chosen measurement missing | x and y hold, then take the whole change. `estimate.missing` names it |
| Yaw missing | Heading holds |
| Wheel slip | Not caught. Needs an estimator that gates against the IMU |

## Tuning

| Setting | How |
|---|---|
| `counts_per_rev` | Spin the wheel 10 turns, divide the count change by 10 |
| `direction` | Push forward (left for a sideways wheel). Count goes down: -1 |
| `diameter` | Push a measured distance, scale until `getX()` matches |
| `offset` | Turn in place 10 times, adjust until x and y return |

The board streams on its own, so a tick never waits for it: it reads what has
arrived and keeps the newest frame. `overruns` counts slow ticks.

## Adding an implementation

Derive from the stage base above, in the same folder:
`sources/<what>_source.h`, `processors/<what>_processor.h` or
`estimators/<what>_estimator.h`. A new control board record type is a
`RecordDecoder` in `control_board_source.h`, passed to its constructor. Source in
`src/`, a test in `tests/`, the source in `lib.mk`, and in `CMakeLists.txt`
unless it calls PROS. Its settings go in a nested `Config`
taken by the constructor. Then add it to the Localizer's `Config`.

## Host tests

From GATR2-Override (Windows: MSYS2 ucrt64 on PATH, `-G "MinGW Makefiles"`):

```sh
cmake -S lib/locaGATR -B build-locagatr
cmake --build build-locagatr --parallel
ctest --test-dir build-locagatr --output-on-failure
```

## Status

43 host tests, builds with PROS 4.2.2. Runs on the Override robot.
