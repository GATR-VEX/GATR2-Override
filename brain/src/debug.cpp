// debug.cpp
// Reads devices through the PROS C API by port, so it needs nothing from the
// subsystems and configures nothing.

#include "debug.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <mutex>
#include <string>

#include "localization.h"
#include "pros/device.h"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"

namespace debug
{
namespace
{

using Ticks = uint32_t;

constexpr uint32_t kTickMs          = 20;
constexpr Ticks    kControllerTicks = 3;   // 60 ms; the controller drops prints under 50 ms apart
constexpr Ticks    kReportTicks     = 10;  // 200 ms
constexpr Ticks    kDetailTicks     = 100; // 2 s
constexpr int      kPorts           = 21;
constexpr uint32_t kExpectedTickHz  = 100; // localization.cpp rate_hz
constexpr uint32_t kExpectedFrameHz = 500; // the control board sends every 2 ms

constexpr auto kController = pros::E_CONTROLLER_MASTER;

// Written by the scheduler task, read by the Debug task.
std::atomic<uint32_t> scheduler_loops{0};
std::atomic<uint32_t> scheduler_worst_us{0}; // since the last report
pros::Mutex           commands_mutex;
std::string           commands = "scheduler not running yet";

// Written by the Debug task every 200 ms, read by anyone.
pros::Mutex    rates_mutex;
LocalizerRates rates;

// Counters at the start of the window, and the window's spread for the 2 s detail.
struct RateWindow {
    uint32_t ticks    = 0;
    uint32_t frames   = 0;
    uint32_t dropped  = 0;
    uint32_t overruns = 0;
    uint32_t stale    = 0; // 20 ms checks in this window that found the board not streaming
    bool     primed   = false;
};
RateWindow     window;
LocalizerRates lowest;  // over the 2 s detail
LocalizerRates highest; // over the 2 s detail
bool           spread_empty = true;

struct Button {
    const char*                  name;
    pros::controller_digital_e_t id;
};

constexpr Button kButtons[] = {
    {"A", pros::E_CONTROLLER_DIGITAL_A},       {"B", pros::E_CONTROLLER_DIGITAL_B},
    {"X", pros::E_CONTROLLER_DIGITAL_X},       {"Y", pros::E_CONTROLLER_DIGITAL_Y},
    {"L1", pros::E_CONTROLLER_DIGITAL_L1},     {"L2", pros::E_CONTROLLER_DIGITAL_L2},
    {"R1", pros::E_CONTROLLER_DIGITAL_R1},     {"R2", pros::E_CONTROLLER_DIGITAL_R2},
    {"UP", pros::E_CONTROLLER_DIGITAL_UP},     {"DOWN", pros::E_CONTROLLER_DIGITAL_DOWN},
    {"LEFT", pros::E_CONTROLLER_DIGITAL_LEFT}, {"RIGHT", pros::E_CONTROLLER_DIGITAL_RIGHT},
};

using ButtonMask = uint32_t; // bit i: kButtons[i] held

ButtonMask heldButtons() {
    ButtonMask held = 0;
    for (std::size_t i = 0; i < std::size(kButtons); ++i) {
        if (pros::c::controller_get_digital(kController, kButtons[i].id) == 1) {
            held |= ButtonMask{1} << i;
        }
    }
    return held;
}

std::string buttonNames(ButtonMask mask) {
    std::string names;
    for (std::size_t i = 0; i < std::size(kButtons); ++i) {
        if (mask & (ButtonMask{1} << i)) {
            names += names.empty() ? "" : " ";
            names += kButtons[i].name;
        }
    }
    return names.empty() ? "none" : names;
}

// Every press and release, so a tap shorter than a report still shows.
void logButtonChanges(ButtonMask held, ButtonMask previous) {
    const auto changed = held ^ previous;
    for (std::size_t i = 0; i < std::size(kButtons); ++i) {
        const auto bit = ButtonMask{1} << i;
        if (changed & bit) {
            log("button %s %s", kButtons[i].name, held & bit ? "pressed" : "released");
        }
    }
}

double seconds() { return pros::micros() / 1e6; }

const char* yesNo(bool value) { return value ? "yes" : "no"; }

const char* modeName() {
    if (pros::c::competition_is_disabled()) {
        return "DISABLED";
    }
    return pros::c::competition_is_autonomous() ? "AUTONOMOUS" : "DRIVER";
}

const char* deviceName(pros::c::v5_device_e_t type) {
    switch (type) {
        case pros::c::E_DEVICE_NONE: return "-";
        case pros::c::E_DEVICE_MOTOR: return "motor";
        case pros::c::E_DEVICE_ROTATION: return "rotation";
        case pros::c::E_DEVICE_IMU: return "imu";
        case pros::c::E_DEVICE_DISTANCE: return "distance";
        case pros::c::E_DEVICE_RADIO: return "radio";
        case pros::c::E_DEVICE_VISION: return "vision";
        case pros::c::E_DEVICE_ADI: return "adi";
        case pros::c::E_DEVICE_OPTICAL: return "optical";
        case pros::c::E_DEVICE_GPS: return "gps";
        case pros::c::E_DEVICE_AIVISION: return "aivision";
        case pros::c::E_DEVICE_SERIAL: return "serial";
        default: return "unknown";
    }
}

bool isMotor(int port) { return pros::c::get_plugged_type(port) == pros::c::E_DEVICE_MOTOR; }

// One line per call, X, Y and H in turn. A frozen value says STALE in place of
// its unit. Padded so a shorter line clears the last.
void showPoseOnController(Ticks line) {
    const auto pose   = localizer.getPose();
    const auto health = localizerHealth();
    const char* xy    = health.xy_live ? "in" : "STALE";
    switch (line % 3) {
        case 0: pros::c::controller_print(kController, 0, 0, "X %8.2f %-5s ", pose.x, xy); break;
        case 1: pros::c::controller_print(kController, 1, 0, "Y %8.2f %-5s ", pose.y, xy); break;
        default:
            pros::c::controller_print(kController, 2, 0, "H %8.2f %-5s ", pose.heading,
                                      health.heading_live ? "deg" : "STALE");
            break;
    }
}

// Logs the localizer's health when it changes, so an unplug shows on the terminal.
void logHealthChange(const char*& last) {
    const char* now = localizerHealth().text;
    if (now != last) {
        log("localizer: %s", now);
        last = now;
    }
}

// Every 20 ms: whether the board is streaming right now.
void sampleBoard() {
    const auto& board = localizer.getStatus().sensors.board;
    if (!board.port_open || !board.fresh) {
        ++window.stale;
    }
}

// A counter's change, 0 if it went backward (the link reopened).
uint32_t since(uint32_t now, uint32_t then) { return now >= then ? now - then : 0; }

// Every 200 ms: the rates over the window just ended.
void measureRates(Ticks window_ticks) {
    const auto  status = localizer.getStatus();
    const auto& board  = status.sensors.board;
    const auto  per_s  = [&](uint32_t count) { return count * 1000 / (window_ticks * kTickMs); };

    LocalizerRates now;
    if (window.primed) {
        now.tick_hz    = per_s(since(status.ticks, window.ticks));
        now.frame_hz   = per_s(since(board.frames, window.frames));
        now.dropped_hz = per_s(since(board.dropped, window.dropped));
        now.overruns   = since(status.overruns, window.overruns);
    }
    now.stale = window.stale;
    window    = {status.ticks, board.frames, board.dropped, status.overruns, 0, true};
    {
        std::lock_guard lock(rates_mutex);
        rates = now;
    }

    if (spread_empty) {
        lowest = highest = now;
        spread_empty     = false;
        return;
    }
    lowest.tick_hz     = std::min(lowest.tick_hz, now.tick_hz);
    lowest.frame_hz    = std::min(lowest.frame_hz, now.frame_hz);
    highest.tick_hz    = std::max(highest.tick_hz, now.tick_hz);
    highest.frame_hz   = std::max(highest.frame_hz, now.frame_hz);
    highest.dropped_hz = std::max(highest.dropped_hz, now.dropped_hz);
    highest.overruns   += now.overruns;
    highest.stale      += now.stale;
}

// Every 200 ms: mode, scheduler, controller, pose, and what each motor is given.
void report(uint32_t loops_since) {
    const auto worst_us = scheduler_worst_us.exchange(0);
    const auto status   = localizer.getStatus();
    const auto& pose    = status.estimate.pose;
    const auto& vel     = status.velocity;

    // Nonzero when connected. Over the radio it is not the 1 the docs promise.
    const bool connected = pros::c::controller_is_connected(kController) != 0;
    const auto stick     = [](pros::controller_analog_e_t axis) {
        return pros::c::controller_get_analog(kController, axis);
    };

    std::string motors;
    char        item[24];
    for (int port = 1; port <= kPorts; ++port) {
        if (isMotor(port)) {
            std::snprintf(item, sizeof item, " %d:%+.1f", port, pros::c::motor_get_voltage(port) / 1000.0);
            motors += item;
        }
    }

    std::string running;
    {
        std::lock_guard lock(commands_mutex);
        running = commands;
    }

    std::printf("[%9.3f] %-10s | scheduler %2lu loops/200ms, worst %.1f ms | %s\n", seconds(), modeName(),
                static_cast<unsigned long>(loops_since), worst_us / 1000.0, running.c_str());
    std::printf("            controller %s | LY %+4ld LX %+4ld RX %+4ld RY %+4ld | buttons %s\n",
                connected ? "connected" : "NOT CONNECTED", static_cast<long>(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y)),
                static_cast<long>(stick(pros::E_CONTROLLER_ANALOG_LEFT_X)),
                static_cast<long>(stick(pros::E_CONTROLLER_ANALOG_RIGHT_X)),
                static_cast<long>(stick(pros::E_CONTROLLER_ANALOG_RIGHT_Y)), buttonNames(heldButtons()).c_str());
    std::printf("            pose x %8.2f y %8.2f h %7.2f | vel fwd %6.1f left %6.1f in/s turn %6.1f deg/s | "
                "localizer ticks %lu overruns %lu | %s\n",
                pose.x, pose.y, pose.heading, vel.forward, vel.left, vel.turn,
                static_cast<unsigned long>(status.ticks), static_cast<unsigned long>(status.overruns),
                localizerHealth().text);
    std::printf("            motor volts%s\n", motors.empty() ? " none plugged in" : motors.c_str());

    const auto r = localizerRates();
    std::printf("            rates: localizer %3lu Hz (want %lu) | board %3lu frames/s (want %lu), dropped %lu/s | "
                "overruns %lu | board not streaming at %lu of %lu checks%s\n",
                static_cast<unsigned long>(r.tick_hz), static_cast<unsigned long>(kExpectedTickHz),
                static_cast<unsigned long>(r.frame_hz), static_cast<unsigned long>(kExpectedFrameHz),
                static_cast<unsigned long>(r.dropped_hz), static_cast<unsigned long>(r.overruns),
                static_cast<unsigned long>(r.stale), static_cast<unsigned long>(kReportTicks),
                r.tick_hz < kExpectedTickHz * 9 / 10 || r.frame_hz < kExpectedFrameHz * 9 / 10 || r.dropped_hz > 0 ||
                        r.overruns > 0 || r.stale > 0
                    ? "  <-- check"
                    : "");
}

// Every 2 s: competition, battery, every port, every motor in full, the localizer's own report.
void detail() {
    std::printf("[%9.3f] ---- detail ----\n", seconds());
    if (!spread_empty) {
        std::printf("            rates over 2 s: localizer %lu-%lu Hz | board %lu-%lu frames/s, dropped up to %lu/s | "
                    "overruns %lu | board not streaming at %lu of %lu checks\n",
                    static_cast<unsigned long>(lowest.tick_hz), static_cast<unsigned long>(highest.tick_hz),
                    static_cast<unsigned long>(lowest.frame_hz), static_cast<unsigned long>(highest.frame_hz),
                    static_cast<unsigned long>(highest.dropped_hz), static_cast<unsigned long>(highest.overruns),
                    static_cast<unsigned long>(highest.stale), static_cast<unsigned long>(kDetailTicks));
        spread_empty = true;
    }
    std::printf("            competition connected %s, field %s, switch %s | battery %.2f V %.0f%% | "
                "controller battery %ld%%\n",
                yesNo(pros::c::competition_is_connected()), yesNo(pros::c::competition_is_field()),
                yesNo(pros::c::competition_is_switch()), pros::c::battery_get_voltage() / 1000.0,
                pros::c::battery_get_capacity(),
                static_cast<long>(pros::c::controller_get_battery_capacity(kController)));

    std::string ports;
    char        item[24];
    for (int port = 1; port <= kPorts; ++port) {
        std::snprintf(item, sizeof item, " %d:%s", port, deviceName(pros::c::get_plugged_type(port)));
        ports += item;
    }
    std::printf("            ports%s\n", ports.c_str());

    for (int port = 1; port <= kPorts; ++port) {
        if (!isMotor(port)) {
            continue;
        }
        // target: where the last move_absolute sent it, in the motor's encoder units.
        std::printf("            motor %2d: %+6.2f V %+7.1f rpm %5ld mA %5.1f C %5.1f W pos %+8.2f target %+8.2f "
                    "faults 0x%02lx flags 0x%02lx%s\n",
                    port, pros::c::motor_get_voltage(port) / 1000.0, pros::c::motor_get_actual_velocity(port),
                    static_cast<long>(pros::c::motor_get_current_draw(port)),
                    pros::c::motor_get_temperature(port), pros::c::motor_get_power(port),
                    pros::c::motor_get_position(port), pros::c::motor_get_target_position(port),
                    static_cast<unsigned long>(pros::c::motor_get_faults(port)),
                    static_cast<unsigned long>(pros::c::motor_get_flags(port)),
                    pros::c::motor_is_over_temp(port) == 1 ? " OVER TEMP" : "");
    }

    std::printf("%s\n", localizer.describe().c_str());
}

void run(void*) {
    log("debug: task running, report every %lu ms, detail every %lu ms",
        static_cast<unsigned long>(kReportTicks * kTickMs), static_cast<unsigned long>(kDetailTicks * kTickMs));

    Ticks       tick       = 0;
    uint32_t    loops_last = 0;
    ButtonMask  buttons    = 0;
    const char* health     = nullptr;
    uint32_t   next       = pros::millis();
    while (true) {
        const auto held = heldButtons();
        logButtonChanges(held, buttons);
        buttons = held;
        logHealthChange(health);
        sampleBoard();

        if (tick % kControllerTicks == 0) {
            showPoseOnController(tick / kControllerTicks);
        }
        if (tick % kReportTicks == 0) {
            measureRates(kReportTicks);
            const auto loops = scheduler_loops.load();
            report(loops - loops_last);
            loops_last = loops;
        }
        if (tick % kDetailTicks == 0) {
            detail();
        }
        std::fflush(stdout);
        ++tick;
        pros::c::task_delay_until(&next, kTickMs);
    }
}

} // namespace

LocalizerRates localizerRates() {
    std::lock_guard lock(rates_mutex);
    return rates;
}

LocalizerHealth localizerHealth() {
    const auto status = localizer.getStatus();
    const auto& board = status.sensors.board;
    const bool  xy    = board.port_open && board.fresh;
    const bool  imu   = status.sensors.imu.has_value();
    if (status.ticks == 0) {
        return {false, false, "localizer not running, see terminal"};
    }
    if (!board.port_open) {
        return {false, imu, imu ? "LOST: no board port, x y frozen" : "LOST: no board port, no IMU, all frozen"};
    }
    if (!board.fresh) {
        return {false, imu, imu ? "LOST: board not streaming, x y frozen" : "LOST: board and IMU, all frozen"};
    }
    if (!imu) {
        return {xy, false, "LOST: no IMU, heading frozen"};
    }
    return {true, true, "localizer tracking"};
}

void start() {
    static bool started = false;
    if (started) {
        return;
    }
    started = true;
    // Below the scheduler and the localizer, so printing never holds them up.
    pros::c::task_create(&run, nullptr, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "Debug");
}

void log(const char* format, ...) {
    char    text[256];
    va_list args;
    va_start(args, format);
    std::vsnprintf(text, sizeof text, format, args);
    va_end(args);
    std::printf("[%9.3f] %s\n", seconds(), text);
    std::fflush(stdout);
}

void noteSchedulerLoop(uint32_t loop_us) {
    scheduler_loops.fetch_add(1);
    auto worst = scheduler_worst_us.load();
    while (loop_us > worst && !scheduler_worst_us.compare_exchange_weak(worst, loop_us)) {
    }
}

void noteCommands(const std::string& summary) {
    std::lock_guard lock(commands_mutex);
    commands = summary;
}

} // namespace debug
