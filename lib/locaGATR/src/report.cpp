// report.cpp

#include "locagatr/report.h"

#include <cstdarg>
#include <cstdio>

namespace locagatr
{

namespace
{

constexpr std::size_t kCountsPerLine = 3; // seven digit counts still fit

void add(std::string& out, const char* format, ...) {
    char    buffer[96];
    va_list args;
    va_start(args, format);
    std::vsnprintf(buffer, sizeof buffer, format, args);
    va_end(args);
    out += buffer;
}

void estimator(std::string& out, const Config& config, const Estimate& estimate) {
    if (config.estimator == nullptr) {
        out += "no estimator\n";
    } else if (estimate.missing != nullptr) {
        add(out, "%s waiting for %s\n", config.estimator->name(), estimate.missing);
    } else {
        add(out, "%s %s\n", config.estimator->name(),
            estimate.tracking ? "tracking" : "not tracking");
    }
}

void board(std::string& out, const BoardStatus& board) {
    const char* link = !board.port_open ? "no port" : board.fresh ? "streaming" : "silent";
    add(out, "board %s  %lu frames  %lu dropped\n", link, static_cast<unsigned long>(board.frames),
        static_cast<unsigned long>(board.dropped));
    if (board.unhandled_records > 0) {
        add(out, "unhandled %lu, last type 0x%02X port %u\n",
            static_cast<unsigned long>(board.unhandled_records), board.last_unhandled_type,
            board.last_unhandled_port);
    }
}

// The ports with a count, a few per line.
void encoders(std::string& out, const EncoderCounts& counts) {
    std::size_t shown = 0;
    for (std::size_t port = 0; port < counts.size(); ++port) {
        if (!counts[port]) {
            continue;
        }
        const char* separator = shown == 0 ? "" : shown % kCountsPerLine == 0 ? "\n" : "  ";
        add(out, "%sTW%u %ld", separator, static_cast<unsigned>(port),
            static_cast<long>(*counts[port]));
        ++shown;
    }
    out += shown == 0 ? "no encoder counts\n" : "\n";
}

void imu(std::string& out, const std::optional<ImuSample>& imu) {
    if (imu) {
        add(out, "imu %.1f  pitch %.1f  roll %.1f\n", imu->rotation, imu->pitch, imu->roll);
    } else {
        out += "no imu\n";
    }
}

void measurement(std::string& out, const Measurement& m) {
    out += m.name;
    if (m.forward) {
        add(out, " fwd %.2f", *m.forward);
    }
    if (m.lateral) {
        add(out, " lat %.2f", *m.lateral);
    }
    if (m.yaw) {
        add(out, " yaw %.1f", *m.yaw);
    }
    if (m.pitch) {
        add(out, " pitch %.1f", *m.pitch);
    }
    if (m.roll) {
        add(out, " roll %.1f", *m.roll);
    }
    out += '\n';
}

} // namespace

std::string describe(const Config& config, const Status& status) {
    std::string out;
    const auto& pose = status.estimate.pose;
    add(out, "x %.2f  y %.2f  h %.1f\n", pose.x, pose.y, pose.heading);
    const auto& v = status.velocity;
    add(out, "speed fwd %.1f  left %.1f  turn %.1f\n", v.forward, v.left, v.turn);
    estimator(out, config, status.estimate);
    board(out, status.sensors.board);
    encoders(out, status.sensors.encoder_counts);
    imu(out, status.sensors.imu);
    for (const auto& m : status.motion) {
        measurement(out, m);
    }
    add(out, "%lu ticks  %lu overruns\n", static_cast<unsigned long>(status.ticks),
        static_cast<unsigned long>(status.overruns));
    return out;
}

} // namespace locagatr
