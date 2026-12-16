#include "main.h"

#include "commands/scheduler.h"
#include "commands/commands.h"
#include "controllers/command_controller.h"

#include "pros/screen.h"

#include "subsystems/drivetrain.h"
#include "subsystems/elevator.h"
#include "subsystems/arm.h"
#include "subsystems/manipulator.h"

namespace {
    constexpr uint32_t LOOP_PERIOD_MS = 10;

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

    CommandPtr autonomousRoutine() {
        return commands::sequence(
            commands::print("No Autonomous routine has been scheduled, because they dont exist dummy")
        );
    }

    void schedulerLoop() {
        uint32_t now = pros::millis();

        RobotMode previous_mode = RobotMode::DISABLED;

        while (true) {
            const RobotMode mode = getRobotMode();

            if (mode != previous_mode) {
                Scheduler::cancelAll();

                if (mode == RobotMode::AUTONOMOUS) {
                    autonomousRoutine().schedule();
                }

                previous_mode = mode;
            }

            Scheduler::run();
            pros::Task::delay_until(&now, LOOP_PERIOD_MS);
        }
    }
}

void initialize() {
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

	pros::screen::print(pros::E_TEXT_MEDIUM, 0, "im alive");
    static pros::Task scheduler_task(schedulerLoop, "Command Scheduler");
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {}
