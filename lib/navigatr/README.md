# navigatr

Path following for a holonomic drive: a list of points in, a robot-frame
velocity command (`vx`, `vy`, `omega`) out each tick. Written by the path
planning side; copied from gatr2-2027 (`navigatr/`, commit d61f6f9) as is.

Not called from the robot yet: nothing turns the command into wheel speeds.

```cpp
#include "navigatr/Follower.hpp"

navigatr::Follower follower;
navigatr::follower::start(follower, trajectory, pose, velocities, configuration);
// every 10 ms, until follower.state is no longer FOLLOWING:
const auto command = navigatr::follower::update(follower, pose, velocities, 0.01);
```

Pose from locaGATR: `{{pose.x, pose.y}, navigatr::rotation2d::from_degrees(pose.heading)}`.
