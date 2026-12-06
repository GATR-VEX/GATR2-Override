// control_board_source.h
// The control board: each tick, the newest frame it streamed, each record to
// the decoder for its sensor type. Records with no decoder are counted in
// SensorMap::board. A Smart Port that does not open is tried again every
// kRetryReads reads.

#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "brainlink/wire.h"
#include "locagatr/link.h"
#include "locagatr/sources/source.h"
#include "records/encoder.h"

namespace locagatr
{

// One control board record type into the SensorMap.
class RecordDecoder {
  public:
    virtual ~RecordDecoder() = default;
    virtual uint8_t sensorType() const = 0;
    virtual void    decode(const brainlink::Record& record, SensorMap& sensors) const = 0;
};

// Encoder records to SensorMap::encoder_counts, by board connector. The default.
class EncoderCountDecoder : public RecordDecoder {
  public:
    uint8_t sensorType() const override { return records::encoder::kSensorType; }

    void decode(const brainlink::Record& record, SensorMap& sensors) const override {
        if (record.port < kBoardPorts) {
            sensors.encoder_counts[record.port] =
                records::encoder::read(record.data.data(), record.size);
        }
    }
};

class ControlBoardSource : public Source {
  public:
    static constexpr uint32_t kRetryReads = 50; // about 0.5 s at 100 Hz

    using Decoders = std::vector<const RecordDecoder*>; // at most one per sensor type

    struct Config {
        uint8_t  port     = 0;      // Smart Port wired to the board, 1..21
        int32_t  baud     = 921600; // same as the board firmware
        uint32_t stale_us = 20000;  // no frame for this long: not fresh
    };

    explicit ControlBoardSource(const Config& config)
        : config_(config), decoders_{&encoder_counts_} {}
    ControlBoardSource(const Config& config, Decoders decoders)
        : config_(config), decoders_(std::move(decoders)) {}
    ControlBoardSource(const ControlBoardSource&)            = delete;
    ControlBoardSource& operator=(const ControlBoardSource&) = delete;

    const char* name() const override { return "control board"; }
    bool        begin() override;
    void        read(SensorMap& sensors) override;

    // Part of read(), for tests.
    void decode(const Poll& poll, const LinkStats& stats, SensorMap& sensors);

    // Part of begin(), for tests.
    bool buildTable();

  private:
    bool open();

    Config                                config_;
    EncoderCountDecoder                   encoder_counts_;
    Decoders                              decoders_;
    std::array<const RecordDecoder*, 256> by_type_{};
    std::optional<Link>                   link_;
    Timing                                timing_;
    uint32_t                              retry_in_  = 0; // reads until the next open
    uint32_t                              unhandled_ = 0;
    uint8_t                               last_type_ = 0;
    uint8_t                               last_port_ = 0;
};

} // namespace locagatr
