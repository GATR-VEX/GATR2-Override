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
   ([gatr2/robot.h](../gatr2/include/gatr2/robot.h)), each source, processor
   and estimator with its own settings, then the Localizer:

   ```cpp
   const gatr2::TrackingWheel kForwardTrackingWheel{
       .name = "forward_tracking_wheel", .port = 0, .axis = gatr2::Axis::kForward,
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
       .sources    = {{&vex_imu, true}, {&control_board, true}},
       .processors = {{&tracking_wheels, true}, {&imu, true}},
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
| `setPose(x, y, heading)` | Sets the pose. Waits about one tick |
| `getStatus()` | Last tick: raw readings, measurements, estimate, what runs |
| `describe()` | The status as text |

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
stage. `enabled = false` turns an entry off without deleting it. Each source,
processor and estimator takes its own `Config` when it is made: a port, the
wheels, the measurements to use. No estimator: the pose holds.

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

```
sources     VEX IMU: ok | control board: FAILED
processors  tracking wheels: ok | wheel pair: off | IMU: ok
estimator   odometry: waiting for "sideways_tracking_wheel"
board       not streaming, 0 frames, 0 dropped, 0 unhandled records
motion      VEX_IMU yaw 91.2 pitch 0.4 roll -0.1 | forward_tracking_wheel fwd 12.00
pose        x 12.30 y 0.40 heading 91.2
ticks       412, 0 overruns
```

`FAILED`: could not begin (bad port, missing config). `off`: disabled.

## Faults

| Fault | Result |
|---|---|
| Board frames lost | Nothing lost, caught up on the next frame; counted in `dropped` |
| Board port fails to open | Retried about every 0.5 s; status says `port not open` |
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

44 host tests, builds with PROS 4.2.2. Runs on the Override robot.
