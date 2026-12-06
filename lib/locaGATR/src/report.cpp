// report.cpp

#include "locagatr/report.h"

#include <cstdarg>
#include <cstdio>

namespace locagatr
{

namespace
{

void add(std::string& out, const char* format, ...) {
    char    buffer[96];
    va_list args;
    va_start(args, format);
    std::vsnprintf(buffer, sizeof buffer, format, args);
    va_end(args);
    out += buffer;
}

} // namespace

std::string describe(const Config& config, const Status& status) {
    std::string out;
    if (config.estimator == nullptr) {
        out += "estimator   none\n";
    } else if (status.estimate.missing != nullptr) {
        add(out, "estimator   %s: waiting for \"%s\"\n", config.estimator->name(),
            status.estimate.missing);
    } else {
        add(out, "estimator   %s: ", config.estimator->name());
        out += status.estimate.tracking ? "tracking\n" : "not tracking\n";
    }

    const auto& board = status.sensors.board;
    add(out, "board       %s, %lu frames, %lu dropped, %lu unhandled records",
        !board.port_open ? "port not open" : board.fresh ? "streaming" : "not streaming",
        static_cast<unsigned long>(board.frames), static_cast<unsigned long>(board.dropped),
        static_cast<unsigned long>(board.unhandled_records));
    if (board.unhandled_records > 0) {
        add(out, " (last: type 0x%02X port %u)", board.last_unhandled_type,
            board.last_unhandled_port);
    }
    out += '\n';

    out += "motion      ";
    if (status.motion.count == 0) {
        out += "none";
    }
    const char* separator = "";
    for (const auto& m : status.motion) {
        add(out, "%s%s", separator, m.name);
        separator = " | ";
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
    }
    out += '\n';

    const auto& pose = status.estimate.pose;
    add(out, "pose        x %.2f y %.2f heading %.1f\n", pose.x, pose.y, pose.heading);
    add(out, "ticks       %lu, %lu overruns\n", static_cast<unsigned long>(status.ticks),
        static_cast<unsigned long>(status.overruns));
    return out;
}

} // namespace locagatr
