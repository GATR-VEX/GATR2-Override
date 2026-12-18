#include "main.h"
#include "positions.h"

#include "commands/scheduler.h"
#include "commands/commands.h"
#include "controllers/command_controller.h"

#include "pros/screen.h"

#include "subsystems/drivetrain.h"
#include "subsystems/elevator.h"
#include "subsystems/arm.h"
#include "subsystems/manipulator.h"
#include <numbers>

namespace {
    constexpr uint32_t LOOP_PERIOD_MS = 10;

    enum class RobotMode {
        DISABLED,
        AUTONOMOUS,
        TELEOP
    };

	static constexpr double PI = std::numbers::pi_v<double>;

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
            		return -0;
        		},
        		[&controller] {
            		return -controller.getRightX();
        		},
        		[] {
            		return false;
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
