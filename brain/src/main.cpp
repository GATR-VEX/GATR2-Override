#include "main.h"

#include <cstdio>

#include "commands/scheduler.h"
#include "commands/commands.h"
#include "controllers/command_controller.h"

#include "pros/screen.h"

#include "debug.h"
#include "localization.h"

#include "subsystems/drivetrain.h"
#include "subsystems/elevator.h"
#include "subsystems/arm.h"
#include "subsystems/manipulator.h"

namespace {
    constexpr uint32_t LOOP_PERIOD_MS = 10;

    // Against the red wall, halfway up it, facing blue. docs/field-frame.md.
    constexpr locagatr::Pose kStartPose{7.5, 69.5, 0};

    // Brain screen refresh, in scheduler loops.
    constexpr uint32_t kScreenLoops = 10;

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

    // What the drivetrain is running, for the debug report.
    const char* driveCommand(Drivetrain& drivetrain) {
        const auto* running = Scheduler::getRequiring(&drivetrain);
        if (running == nullptr) {
            return "nothing";
        }
        return running == Scheduler::getDefaultCommand(&drivetrain) ? "teleopDrive (default)" : "another command";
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

    void configureBindings(CommandController& controller, Drivetrain& drivetrain, Elevator& elevator, Arm& arm, Manipulator& manipulator) {
		Scheduler::setDefaultCommand(
			&drivetrain,
			drivetrain.teleopDrive(
        		[&controller] {
            		return controller.getLeftY();
        		},
        		[&controller] {
            		return -controller.getLeftX();
        		},
        		[&controller] {
            		return -controller.getRightX();
        		},
        		[] {
            		return true;
        		}
			)
		);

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

		controller.a().onTrue(
    		commands::sequence(
        		commands::parallel(
					elevator.runToPosition(3.5),
            		arm.runToPosition(-3.14 / 4),
            		manipulator.runPivotToPosition(3.14 / 2)
        		)
			)
		);

		controller.b().whileTrue(
			manipulator.runRollerVoltage(-12.0)
		);

		controller.x().onTrue(
			commands::parallel(
				arm.runToPosition(-3.14/ 2.3),
				manipulator.runPivotToPosition(0.0)
			)
		);
    }

    // Test route: 24 in forward, then 24 in left, ending facing +y.
    CommandPtr autonomousRoutine(Drivetrain& drivetrain) {
        return commands::sequence(
            commands::runOnce([] { localizer.setPose(kStartPose); }),
            drivetrain.followPath({{31.5, 69.5}, {31.5, 93.5}}, 90).withTimeout(10)
        );
    }

    void showPose() {
        const auto pose = localizer.getPose();
        pros::screen::print(pros::E_TEXT_MEDIUM, 1, "x %8.2f  y %8.2f  h %6.1f", pose.x, pose.y, pose.heading);
    }

    void schedulerLoop(Drivetrain& drivetrain) {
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
                    autonomousRoutine(drivetrain).schedule();
                }

                previous_mode = mode;
            }

            const auto run_start = pros::micros();
            Scheduler::run();
            debug::noteSchedulerLoop(static_cast<uint32_t>(pros::micros() - run_start), driveCommand(drivetrain));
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
    debug::log("init: localizer %s", started ? "running" : "DID NOT START");
    std::printf("%s\n", localizer.describe().c_str());
    localizer.setPose(kStartPose);
    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "%-48s", started ? "localizer running" : "localizer did not start, see terminal");

    static CommandController controller(pros::E_CONTROLLER_MASTER);

	static Drivetrain drivetrain;
    static Elevator elevator;
	static Arm arm;
	static Manipulator manipulator;

    debug::log("init: subsystems constructed");

	Scheduler::registerSubsystem(&drivetrain);
    Scheduler::registerSubsystem(&elevator);
	Scheduler::registerSubsystem(&arm);
	Scheduler::registerSubsystem(&manipulator);

    configureBindings(controller, drivetrain, elevator, arm, manipulator);

    static pros::Task scheduler_task([] { schedulerLoop(drivetrain); }, "Command Scheduler");
    debug::log("init: done, scheduler task started");
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {}
