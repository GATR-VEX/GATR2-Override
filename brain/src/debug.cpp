// debug.cpp
// Reads devices through the PROS C API by port, so it needs nothing from the
// subsystems and configures nothing.

#include "debug.h"

#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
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

constexpr auto kController = pros::E_CONTROLLER_MASTER;

// Written by the scheduler task, read by the Debug task.
std::atomic<uint32_t>    scheduler_loops{0};
std::atomic<uint32_t>    scheduler_worst_us{0}; // since the last report
std::atomic<const char*> drive_command{"scheduler not running yet"};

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

// One line per call, X, Y and H in turn. Padded so a shorter number clears the last.
void showPoseOnController(Ticks line) {
    const auto pose = localizer.getPose();
    switch (line % 3) {
        case 0: pros::c::controller_print(kController, 0, 0, "X %8.2f in    ", pose.x); break;
        case 1: pros::c::controller_print(kController, 1, 0, "Y %8.2f in    ", pose.y); break;
        default: pros::c::controller_print(kController, 2, 0, "H %8.2f deg   ", pose.heading); break;
    }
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
    const auto button = [](pros::controller_digital_e_t b) {
        return pros::c::controller_get_digital(kController, b);
    };

    std::string motors;
    char        item[24];
    for (int port = 1; port <= kPorts; ++port) {
        if (isMotor(port)) {
            std::snprintf(item, sizeof item, " %d:%+.1f", port, pros::c::motor_get_voltage(port) / 1000.0);
            motors += item;
        }
    }

    std::printf("[%9.3f] %-10s | scheduler %2lu loops/200ms, worst %.1f ms | drive: %s\n", seconds(),
                modeName(), static_cast<unsigned long>(loops_since), worst_us / 1000.0, drive_command.load());
    std::printf("            controller %s | LY %+4ld LX %+4ld RX %+4ld RY %+4ld | R1 %ld R2 %ld A %ld B %ld X %ld\n",
                connected ? "connected" : "NOT CONNECTED", static_cast<long>(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y)),
                static_cast<long>(stick(pros::E_CONTROLLER_ANALOG_LEFT_X)),
                static_cast<long>(stick(pros::E_CONTROLLER_ANALOG_RIGHT_X)),
                static_cast<long>(stick(pros::E_CONTROLLER_ANALOG_RIGHT_Y)),
                static_cast<long>(button(pros::E_CONTROLLER_DIGITAL_R1)),
                static_cast<long>(button(pros::E_CONTROLLER_DIGITAL_R2)),
                static_cast<long>(button(pros::E_CONTROLLER_DIGITAL_A)),
                static_cast<long>(button(pros::E_CONTROLLER_DIGITAL_B)),
                static_cast<long>(button(pros::E_CONTROLLER_DIGITAL_X)));
    std::printf("            pose x %8.2f y %8.2f h %7.2f | vel fwd %6.1f left %6.1f in/s turn %6.1f deg/s | "
                "localizer ticks %lu overruns %lu\n",
                pose.x, pose.y, pose.heading, vel.forward, vel.left, vel.turn,
                static_cast<unsigned long>(status.ticks), static_cast<unsigned long>(status.overruns));
    std::printf("            motor volts%s\n", motors.empty() ? " none plugged in" : motors.c_str());
}

// Every 2 s: competition, battery, every port, every motor in full, the localizer's own report.
void detail() {
    std::printf("[%9.3f] ---- detail ----\n", seconds());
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
        std::printf("            motor %2d: %+6.2f V %+7.1f rpm %5ld mA %5.1f C %5.1f W faults 0x%02lx flags "
                    "0x%02lx%s\n",
                    port, pros::c::motor_get_voltage(port) / 1000.0, pros::c::motor_get_actual_velocity(port),
                    static_cast<long>(pros::c::motor_get_current_draw(port)),
                    pros::c::motor_get_temperature(port), pros::c::motor_get_power(port),
                    static_cast<unsigned long>(pros::c::motor_get_faults(port)),
                    static_cast<unsigned long>(pros::c::motor_get_flags(port)),
                    pros::c::motor_is_over_temp(port) == 1 ? " OVER TEMP" : "");
    }

    std::printf("%s\n", localizer.describe().c_str());
}

void run(void*) {
    log("debug: task running, report every %lu ms, detail every %lu ms",
        static_cast<unsigned long>(kReportTicks * kTickMs), static_cast<unsigned long>(kDetailTicks * kTickMs));

    Ticks    tick        = 0;
    uint32_t loops_last  = 0;
    uint32_t next        = pros::millis();
    while (true) {
        if (tick % kControllerTicks == 0) {
            showPoseOnController(tick / kControllerTicks);
        }
        if (tick % kReportTicks == 0) {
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

void noteSchedulerLoop(uint32_t loop_us, const char* command) {
    scheduler_loops.fetch_add(1);
    auto worst = scheduler_worst_us.load();
    while (loop_us > worst && !scheduler_worst_us.compare_exchange_weak(worst, loop_us)) {
    }
    drive_command.store(command);
}

} // namespace debug
