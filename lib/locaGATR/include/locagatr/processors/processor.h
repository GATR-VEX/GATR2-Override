// processor.h
// Stage 2, processing: Processor[] -> MotionMap, inches and degrees. Portable.

#pragma once
#include <array>
#include <cstddef>
#include <cstring>
#include <optional>

#include "locagatr/sources/source.h"

namespace locagatr
{

constexpr std::size_t kMaxMeasurements = 12;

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

struct MotionMap {
    std::array<Measurement, kMaxMeasurements> entries{};
    std::size_t                               count = 0;

    // A new, empty measurement; null when full.
    Measurement* add(const char* name) {
        if (count == entries.size()) {
            return nullptr;
        }
        auto& m = entries[count++];
        m       = Measurement{};
        m.name  = name;
        return &m;
    }

    // The filled entries: for (const auto& m : motion).
    const Measurement* begin() const { return entries.data(); }
    const Measurement* end() const { return entries.data() + count; }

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
