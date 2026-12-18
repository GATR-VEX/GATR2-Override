#include "main.h"
#include "positions.h"

#include <cstdio>
#include <string>

#include "commands/scheduler.h"
#include "commands/commands.h"
#include "controllers/command_controller.h"

#include "pros/screen.h"

#include "autons.h"
#include "chassis.h"
#include "debug.h"
#include "localization.h"

#include "subsystems/elevator.h"
#include "subsystems/arm.h"
#include "subsystems/manipulator.h"

namespace {
    constexpr uint32_t LOOP_PERIOD_MS = 10;

    // Against the red wall, halfway up it, facing blue. docs/field-frame.md.
    constexpr locagatr::Pose kStartPose{7.5, 69.5, 0};

    // Brain screen refresh, in scheduler loops.
    constexpr uint32_t kScreenLoops = 10;

    // Driver control, by EZ-Template in opcontrol().
    //   kArcade: left stick Y drives forward and back, right stick X turns.
    //   kTank:   left stick Y drives the left side, right stick Y the right.
    enum class DriveMode { kArcade, kTank };
    constexpr DriveMode kDriveMode = DriveMode::kArcade;

    enum class RobotMode {
        DISABLED,
        AUTONOMOUS,
        TELEOP
    };

    const char* modeName(RobotMode mode) {
        switch (mode) {
            case RobotMode::DISABLED: return "DISABLED";
            case RobotMode::AUTONOMOUS: return "AUTONOMOUS";
            default: return "DRIVER";
        }
    }

    // A subsystem whose running command goes in the debug output.
    struct Watched {
        const char* name;
        Subsystem*  subsystem;
        Command*    running = nullptr;
    };

    const char* runningName(Subsystem* subsystem, const Command* running) {
        if (running == nullptr) {
            return "idle";
        }
        return running == Scheduler::getDefaultCommand(subsystem) ? "default" : "command";
    }

    // Logs every change of what a subsystem runs, and keeps the report's summary current.
    void watchCommands(std::vector<Watched>& watched) {
        bool changed = false;
        for (auto& w : watched) {
            auto* now = Scheduler::getRequiring(w.subsystem);
            if (now != w.running) {
                debug::log("%s: %s -> %s", w.name, runningName(w.subsystem, w.running), runningName(w.subsystem, now));
                w.running = now;
                changed   = true;
            }
        }
        if (!changed) {
            return;
        }
        std::string summary;
        for (const auto& w : watched) {
            summary += summary.empty() ? "" : ", ";
            summary += std::string(w.name) + " " + runningName(w.subsystem, w.running);
        }
        debug::noteCommands(summary);
    }

    RobotMode getRobotMode() {
        if (pros::competition::is_disabled()) {
            return RobotMode::DISABLED;
        }

        if (pros::competition::is_autonomous()) {
            return RobotMode::AUTONOMOUS;
        }

        return RobotMode::TELEOP;
    }

    void configureBindings(CommandController& controller, Elevator& elevator, Arm& arm, Manipulator& manipulator) {
		Scheduler::setDefaultCommand(
            &elevator,
            elevator.manual(
                [&controller] {
                    return controller.getController().get_digital(pros::E_CONTROLLER_DIGITAL_R1) == 1;
                },
                [&controller] {
                    return controller.getController().get_digital(pros::E_CONTROLLER_DIGITAL_R2) == 1;
                }
            )
        );

		controller.up().onTrue(
			manipulator.runRollerVoltage(9.0)
		).onFalse(
			manipulator.runRollerVoltage(0.0)

		);

		controller.down().onTrue(
			manipulator.runRollerVoltage(-9.0)
		).onFalse(
			manipulator.runRollerVoltage(0.0)
		);

		controller.a().onTrue(
			commands::sequence(
				elevator.runToPosition(positions::elevator::STAGING_BEFORE_COLLIDE),
				commands::parallel(
					arm.runToPosition(positions::arm::MATCHLOADER),
					manipulator.runPivotToPosition(positions::manipulator::MATCHLOADER)
				),
				elevator.runToPosition(positions::elevator::RETRACTED)
			)
		);

		controller.x().onTrue(
			commands::sequence(
				elevator.runToPosition(positions::elevator::STAGING_BEFORE_COLLIDE),
				commands::parallel(
					arm.runToPosition(positions::arm::HIGH_SCORING_POSITION),
					manipulator.runPivotToPosition(positions::manipulator::SCORE_HIGH)
				)
			)
		);

		controller.y().onTrue(
			commands::sequence(
				elevator.runToPosition(positions::elevator::STAGING_BEFORE_COLLIDE),
				commands::parallel(
					arm.runToPosition(positions::arm::LOW_SCORING_POSITION),
					manipulator.runPivotToPosition(positions::manipulator::SCORE_LOW)
				),
				elevator.runToPosition(positions::elevator::PIN_SCORING_HEIGHT)
			)
		);

		controller.b().onTrue(
			commands::sequence(
				elevator.runToPosition(positions::elevator::STAGING_BEFORE_COLLIDE),
				commands::parallel(
					arm.runToPosition(positions::arm::STOWED),
					manipulator.runPivotToPosition(positions::manipulator::STOWED)
				),
				elevator.runToPosition(positions::elevator::RETRACTED)
			)
		);

		controller.l2().onTrue(
			manipulator.runPivotToPosition(manipulator.getPivotPositionContinuous() + positions::PI)
		);
    }


    // The drive's part of autonomous is in autonomous(), by EZ-Template.
    CommandPtr autonomousRoutine() {
        return commands::sequence(
            commands::print("No autonomous routine for the subsystems yet")
        );
    }

    void showPose() {
        const auto pose = localizer.getPose();
        pros::screen::print(pros::E_TEXT_MEDIUM, 0, "%-48s", debug::localizerHealth().text);
        pros::screen::print(pros::E_TEXT_MEDIUM, 1, "x %8.2f  y %8.2f  h %6.1f", pose.x, pose.y, pose.heading);
        const auto r = debug::localizerRates();
        pros::screen::print(pros::E_TEXT_MEDIUM, 2, "loc %3lu Hz  board %3lu/s  drop %lu/s  over %lu    ",
                            static_cast<unsigned long>(r.tick_hz), static_cast<unsigned long>(r.frame_hz),
                            static_cast<unsigned long>(r.dropped_hz), static_cast<unsigned long>(r.overruns));
    }

    void schedulerLoop(std::vector<Watched>& watched) {
        uint32_t now = pros::millis();
        uint32_t loops = 0;

        RobotMode previous_mode = RobotMode::DISABLED;
        debug::log("scheduler: first loop, mode %s", modeName(getRobotMode()));

        while (true) {
            const RobotMode mode = getRobotMode();

            if (mode != previous_mode) {
                debug::log("scheduler: mode %s -> %s", modeName(previous_mode), modeName(mode));
                Scheduler::cancelAll();

                if (mode == RobotMode::AUTONOMOUS) {
                    autonomousRoutine().schedule();
                }

                previous_mode = mode;
            }

            const auto run_start = pros::micros();
            Scheduler::run();
            debug::noteSchedulerLoop(static_cast<uint32_t>(pros::micros() - run_start));
            watchCommands(watched);
            if (++loops % kScreenLoops == 0) {
                showPose();
            }
            pros::Task::delay_until(&now, LOOP_PERIOD_MS);
        }
    }
}

void initialize() {
    debug::start();
    debug::log("init: start");

    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "IMU calibrating, keep still");
    debug::log("init: localizer.start(), IMU calibrating, about 2 s");
    const bool started = localizer.start();
    debug::log("init: localizer %s", started ? "started" : "DID NOT START");
    std::printf("%s\n", localizer.describe().c_str());
    localizer.setPose(kStartPose);
    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "%-48s", debug::localizerHealth().text);

    // The drive: EZ-Template, its pose from the localizer. Its curve buttons
    // are off, since A and Y are presets.
    connectChassisToLocalizer();
    chassis.opcontrol_curve_buttons_toggle(false);
    chassis.opcontrol_drive_activebrake_set(0.0);
    chassis.opcontrol_curve_default_set(0.0, 0.0);
    autons::setConstants();
    chassis.initialize();
    debug::log("init: chassis connected to the localizer");

    static CommandController controller(pros::E_CONTROLLER_MASTER);

	// Rohan's Drivetrain (mecanum) is not built while EZ-Template drives the
	// same motors as a tank drive. Kept for when the mecanum wheels go back on.
    static Elevator elevator;
	static Arm arm;
	static Manipulator manipulator;

    debug::log("init: subsystems constructed");

    Scheduler::registerSubsystem(&elevator);
	Scheduler::registerSubsystem(&arm);
	Scheduler::registerSubsystem(&manipulator);

    configureBindings(controller, elevator, arm, manipulator);

    static std::vector<Watched> watched{
        {"lift", &elevator}, {"arm", &arm}, {"effector", &manipulator}};

    static pros::Task scheduler_task([] { schedulerLoop(watched); }, "Command Scheduler");
    debug::log("init: done, scheduler task started");
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    chassis.pid_targets_reset();
    chassis.drive_sensor_reset();
    chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
    autons::run();
}

void opcontrol() {
    chassis.drive_brake_set(pros::E_MOTOR_BRAKE_COAST);
    while (true) {
        if (!pros::competition::is_connected() && master.get_digital(pros::E_CONTROLLER_DIGITAL_L1) &&
            master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            debug::log("auton test: start");
            autonomous();
            chassis.drive_brake_set(pros::E_MOTOR_BRAKE_COAST);
            debug::log("auton test: done");
        }

        if (kDriveMode == DriveMode::kTank) {
            chassis.opcontrol_tank();
        } else {
            chassis.opcontrol_arcade_standard(ez::SPLIT);
        }
        pros::delay(ez::util::DELAY_TIME);
    }
}
