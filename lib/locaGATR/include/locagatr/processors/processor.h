// processor.h
// Stage 2, processing: Processor[] -> MotionMap, inches and degrees. Portable.

#pragma once
#include <cstddef>
#include <cstring>
#include <optional>
#include <vector>

#include "locagatr/sources/source.h"

namespace locagatr
{

// One value of a measurement. Unset: not measured this tick.
using Reading = std::optional<double>;

// One measurement, as totals since start.
struct Measurement {
    const char* name = "";
    Reading     forward; // in rolled forward
    Reading     lateral; // in rolled left
    Reading     yaw;     // deg counterclockwise, unwrapped
    Reading     pitch;   // deg
    Reading     roll;    // deg
    // in. Wheel position: forward wheels left of center, sideways ahead of it.
    double offset = 0;
};

// Every measurement this tick, in the order the processors added them.
struct MotionMap {
    std::vector<Measurement> entries;

    // A new, empty measurement. Valid until the next add().
    Measurement& add(const char* name) {
        auto& m = entries.emplace_back();
        m.name  = name;
        return m;
    }

    void clear() { entries.clear(); } // keeps the memory

    // for (const auto& m : motion)
    auto        begin() const { return entries.begin(); }
    auto        end() const { return entries.end(); }
    std::size_t size() const { return entries.size(); }
    bool        empty() const { return entries.empty(); }

    const Measurement* find(const char* name) const {
        if (name == nullptr) {
            return nullptr;
        }
        for (const auto& m : *this) {
            if (std::strcmp(m.name, name) == 0) {
                return &m;
            }
        }
        return nullptr;
    }
};

class Processor {
  public:
    virtual ~Processor() = default;
    virtual const char* name() const = 0;
    // False: start() fails and nothing runs.
    virtual bool begin() { return true; }
    // Earlier processors have already added theirs.
    virtual void process(const SensorMap& sensors, MotionMap& motion) = 0;
};

} // namespace locagatr
