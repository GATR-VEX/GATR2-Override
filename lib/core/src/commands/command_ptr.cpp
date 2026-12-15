#include "commands/command_ptr.h"
#include "commands/command.h"
#include "commands/scheduler.h"
#include "commands/commands.h"
#include "commands/repeat_command.h"
#include "commands/proxy_command.h"

#include <utility>

CommandPtr::CommandPtr(std::unique_ptr<Command> command)
    : command(std::move(command)) {}

CommandPtr::CommandPtr(CommandPtr&& other) noexcept = default;

CommandPtr& CommandPtr::operator=(
    CommandPtr&& other
) noexcept = default;

CommandPtr::~CommandPtr() = default;

Command* CommandPtr::get() const & {
    return command.get();
}

Command* CommandPtr::operator->() const & {
    return get();
}

CommandPtr::operator bool() const {
    return static_cast<bool>(command);
}

std::shared_ptr<Command> CommandPtr::share() && {
    return std::shared_ptr<Command>(std::move(command));
}

void CommandPtr::schedule() && {
    Scheduler::schedule(std::move(*this));
}

CommandPtr CommandPtr::andThen(CommandPtr other) && {
    return commands::sequence(
        std::move(*this),
        std::move(other)
    );
}

CommandPtr CommandPtr::withTimeout(double seconds) && {
    return commands::race(
        std::move(*this),
        commands::waitSeconds(seconds)
    );
}

CommandPtr CommandPtr::until(
    std::function<bool()> condition
) && {
    return commands::race(
        std::move(*this),
        commands::waitUntil(std::move(condition))
    );
}

CommandPtr CommandPtr::with(CommandPtr other) && {
    return commands::parallel(
        std::move(*this),
        std::move(other)
    );
}

CommandPtr CommandPtr::race(CommandPtr other) && {
    return commands::race(
        std::move(*this),
        std::move(other)
    );
}

CommandPtr CommandPtr::repeatedly() && {
    return CommandPtr(
        std::make_unique<RepeatCommand>(std::move(*this))
    );
}

CommandPtr CommandPtr::asProxy() && {
    return CommandPtr(
        std::make_unique<ProxyCommand>(std::move(*this))
    );
}
