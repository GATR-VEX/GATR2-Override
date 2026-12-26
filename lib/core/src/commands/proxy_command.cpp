#include "commands/proxy_command.h"
#include "commands/scheduler.h"

ProxyCommand::ProxyCommand(CommandPtr command) {
	if (!bool(command) || Scheduler::scheduledOrPending(command.get())) {
		std::fprintf(stderr, "%s\n", "Invalid proxy command :(");
		std::abort();
	}

	child = std::move(command).share();
}

void ProxyCommand::initialize() {
	child->schedule();
}

void ProxyCommand::end(bool interrupted) {
	if (interrupted) {
		Scheduler::cancelProxy(child.get());
	}
}

bool ProxyCommand::isFinished() {
	return !Scheduler::scheduledOrPending(child.get());
}
