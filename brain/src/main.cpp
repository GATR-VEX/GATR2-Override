#include "main.h"

#include <cstdio>

#include "commands/scheduler.h"
#include "commands/commands.h"
#include "controllers/command_controller.h"

#include "pros/screen.h"

#include "localization.h"
#include "pursuit.h"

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
            pursuit::follow(drivetrain, {{31.5, 69.5}, {31.5, 93.5}}, 90).withTimeout(10)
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

        while (true) {
            const RobotMode mode = getRobotMode();

            if (mode != previous_mode) {
                Scheduler::cancelAll();

                if (mode == RobotMode::AUTONOMOUS) {
                    autonomousRoutine(drivetrain).schedule();
                }

                previous_mode = mode;
            }

            Scheduler::run();
            if (++loops % kScreenLoops == 0) {
                showPose();
            }
            pros::Task::delay_until(&now, LOOP_PERIOD_MS);
        }
    }
}

void initialize() {
    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "IMU calibrating, keep still");
    const bool started = localizer.start(); // about 2 s
    std::printf("%s\n", localizer.describe().c_str());
    localizer.setPose(kStartPose);
    pros::screen::print(pros::E_TEXT_MEDIUM, 0, "%-48s", started ? "localizer running" : "localizer did not start, see terminal");

    static CommandController controller(pros::E_CONTROLLER_MASTER);

	static Drivetrain drivetrain;
    static Elevator elevator;
	static Arm arm;
	static Manipulator manipulator;

	Scheduler::registerSubsystem(&drivetrain);
    Scheduler::registerSubsystem(&elevator);
	Scheduler::registerSubsystem(&arm);
	Scheduler::registerSubsystem(&manipulator);

    configureBindings(controller, drivetrain, elevator, arm, manipulator);

    static pros::Task scheduler_task([] { schedulerLoop(drivetrain); }, "Command Scheduler");
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {}
