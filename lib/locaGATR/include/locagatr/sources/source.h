// source.h
// Stage 1, acquisition: Source[] -> SensorMap, raw readings. Portable.

#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "locagatr/types.h"

namespace locagatr
{

// Control board connectors a reading can come from (0 = TW0).
constexpr std::size_t kBoardPorts = 8;

// One connector's count. None: no reading this tick.
using EncoderCount  = std::optional<int32_t>;
using EncoderCounts = std::array<EncoderCount, kBoardPorts>; // by board connector

struct ImuSample {
    double  rotation = 0; // deg counterclockwise since calibration, unwrapped
    double  pitch    = 0; // deg
    double  roll     = 0; // deg
    Vector3 gyro;         // deg/s, sensor axes as PROS reports them
    Vector3 accel;        // g, sensor axes as PROS reports them
};

struct BoardStatus {
    bool     port_open           = false; // the Smart Port is open; retried until it is
    bool     fresh               = false; // frames are arriving
    bool     restarted           = false; // its counts started over this tick
    uint32_t frames              = 0;     // good frames, since start
    uint32_t dropped             = 0;     // frames lost on the way, since start
    uint32_t unhandled_records   = 0; // records with no decoder, since start
    uint8_t  last_unhandled_type = 0;
    uint8_t  last_unhandled_port = 0;
};

// Every raw reading this tick, each source filling its own fields.
struct SensorMap {
    uint64_t                 time_us = 0;
    double                   dt      = 0; // s since the previous tick; 0 on the first
    BoardStatus              board;
    EncoderCounts            encoder_counts{};
    std::optional<ImuSample> imu;
};

class Source {
  public:
    virtual ~Source() = default;
    virtual const char* name() const = 0;
    // From Localizer::start(). False: start() fails and nothing runs.
    virtual bool begin() { return true; }
    virtual void read(SensorMap& sensors) = 0;
};

} // namespace locagatr
