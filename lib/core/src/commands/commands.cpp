#include "commands/commands.h"
#include "commands/functional_command.h"
#include "commands/wait_command.h"
#include "commands/conditional_command.h"
#include "commands/select_command.h"
#include "commands/deferred_command.h"
#include "commands/sequential_command_group.h"
#include "commands/parallel_command_group.h"
#include "commands/parallel_deadline_group.h"
#include "commands/parallel_race_group.h"

#include <cstdio>
#include <utility>

namespace commands {
    CommandPtr none() {
        return runOnce([] {});
    }

    CommandPtr idle(Requirements requirements) {
        return run([] {}, std::move(requirements));
    }

    CommandPtr run(Action action, Requirements requirements) {
        return CommandPtr(
            std::make_unique<FunctionalCommand>(
                nullptr,
                std::move(action),
                nullptr,
                nullptr,
                std::move(requirements)
            )
        );
    }

    CommandPtr runOnce(Action action, Requirements requirements) {
        return CommandPtr(
            std::make_unique<FunctionalCommand>(
                std::move(action),
                nullptr,
                nullptr,
                [] { return true; },
                std::move(requirements)
            )
        );
    }

    CommandPtr runEnd(Action run, Action end, Requirements requirements) {
        return CommandPtr(
            std::make_unique<FunctionalCommand>(
                nullptr,
                std::move(run),
                [end = std::move(end)](bool) {
                    end();
                },
                nullptr,
                std::move(requirements)
            )
        );
    }

    CommandPtr startEnd(Action start, Action end, Requirements requirements) {
        return CommandPtr(
            std::make_unique<FunctionalCommand>(
                std::move(start),
                nullptr,
                [end = std::move(end)](bool) {
                    end();
                },
                nullptr,
                std::move(requirements)
            )
        );
    }

    CommandPtr startRun(Action start, Action run, Requirements requirements) {
        return CommandPtr(
            std::make_unique<FunctionalCommand>(
                std::move(start),
                std::move(run),
                nullptr,
                nullptr,
                std::move(requirements)
            )
        );
    }

    CommandPtr print(std::string message) {
        return runOnce([message = std::move(message)] {
			std::printf("%s\n", message.c_str());
        });
    }

    CommandPtr waitSeconds(double seconds) {
        return CommandPtr(std::make_unique<WaitCommand>(seconds));
    }

    CommandPtr waitUntil(Condition condition) {
        return CommandPtr(
            std::make_unique<FunctionalCommand>(
                nullptr,
                nullptr,
                nullptr,
                std::move(condition)
            )
        );
    }

    CommandPtr either(CommandPtr on_true, CommandPtr on_false, Condition condition) {
        return CommandPtr(
            std::make_unique<ConditionalCommand>(
                std::move(on_true),
                std::move(on_false),
                std::move(condition)
            )
        );
    }

    CommandPtr detail::selectByIndex(std::function<std::size_t()> selector, CommandList children) {
        return CommandPtr(
            std::make_unique<SelectCommand>(
                std::move(selector),
                std::move(children)
            )
        );
    }

    CommandPtr defer(Supplier supplier, Requirements requirements) {
        return CommandPtr(
            std::make_unique<DeferredCommand>(
                std::move(supplier),
                std::move(requirements)
            )
        );
    }

    CommandPtr sequence(CommandList commands) {
        return CommandPtr(
            std::make_unique<SequentialCommandGroup>(std::move(commands))
        );
    }

    CommandPtr parallel(CommandList commands) {
        return CommandPtr(
            std::make_unique<ParallelCommandGroup>(std::move(commands))
        );
    }

    CommandPtr race(CommandList commands) {
        return CommandPtr(
            std::make_unique<ParallelRaceGroup>(
                std::move(commands)
            )
        );
    }

    CommandPtr deadline(CommandPtr deadline, CommandList commands) {
        return CommandPtr(
            std::make_unique<ParallelDeadlineGroup>(
                std::move(deadline),
                std::move(commands)
            )
        );
    }
}
