// control_board_source.cpp

#include "locagatr/sources/control_board_source.h"

#include <span>

#include "locagatr/smart_port.h"

namespace locagatr
{

bool ControlBoardSource::buildTable() {
    by_type_.fill(nullptr);
    for (const auto* decoder : decoders_) {
        auto& slot = by_type_[decoder->sensorType()];
        if (slot != nullptr) {
            return false; // two decoders for one sensor type
        }
        slot = decoder;
    }
    return true;
}

bool ControlBoardSource::begin() {
    if (!buildTable() || config_.port < 1 || config_.port > 21) {
        return false;
    }
    timing_          = Timing{};
    timing_.stale_us = config_.stale_us;
    link_.reset();
    retry_in_ = 0;
    open();
    return true; // a port that did not open is tried again from read()
}

bool ControlBoardSource::open() {
    const auto io = openSmartPort(config_.port, config_.baud);
    if (!io) {
        return false;
    }
    link_.emplace(*io, timing_);
    return true;
}

void ControlBoardSource::read(SensorMap& sensors) {
    if (!link_) {
        if (retry_in_ > 0) {
            --retry_in_;
        } else if (!open()) {
            retry_in_ = kRetryReads;
        }
    }
    if (!link_) {
        decode(Poll{}, LinkStats{}, sensors);
        sensors.board.port_open = false;
        return;
    }
    const auto poll = link_->read();
    decode(poll, link_->stats(), sensors);
    sensors.board.port_open = true;
}

void ControlBoardSource::decode(const Poll& poll, const LinkStats& stats, SensorMap& sensors) {
    auto& board     = sensors.board;
    board.fresh     = poll.fresh;
    board.restarted = poll.restarted;
    board.frames    = stats.frames;
    board.dropped   = stats.dropped;

    if (poll.updated) {
        const auto records = std::span(poll.readings.records).first(poll.readings.count);
        for (const auto& record : records) {
            const auto* decoder = by_type_[record.sensor_type];
            if (decoder != nullptr) {
                decoder->decode(record, sensors);
            } else {
                ++unhandled_;
                last_type_ = record.sensor_type;
                last_port_ = record.port;
            }
        }
    }
    board.unhandled_records   = unhandled_;
    board.last_unhandled_type = last_type_;
    board.last_unhandled_port = last_port_;
}

} // namespace locagatr
