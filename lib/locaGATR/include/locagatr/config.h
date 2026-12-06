// config.h
// What the Localizer runs. Each source, processor and estimator holds its own
// settings.
// Portable.

#pragma once
#include <cstdint>
#include <vector>

#include "locagatr/types.h"

namespace locagatr
{

class Source;
class Processor;
class Estimator;

template <typename T> struct Enabled {
    T*   implementation = nullptr;
    bool enabled        = true; // false: never begun, never run
};

struct Config {
    uint32_t                        rate_hz = 100; // ticks per second
    Pose                            start_pose{};
    std::vector<Enabled<Source>>    sources;
    std::vector<Enabled<Processor>> processors;
    Estimator*                      estimator = nullptr; // null: none, the pose holds
};

} // namespace locagatr
