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

using Sources    = std::vector<Source*>;
using Processors = std::vector<Processor*>;

struct Config {
    uint32_t   rate_hz = 100; // ticks per second
    Pose       start_pose{};
    Sources    sources;    // run in order
    Processors processors; // run in order
    Estimator* estimator = nullptr; // null: none, the pose holds
};

} // namespace locagatr
