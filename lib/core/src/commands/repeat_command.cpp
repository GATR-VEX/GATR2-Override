#include "commands/repeat_command.h"

RepeatCommand::RepeatCommand(CommandPtr child): CommandGroup(commands::detail::makeCommandList(std::move(child))) {}

void RepeatCommand::initialize() {
	children.front()->initialize();
	running = true;
}

void RepeatCommand::execute() {
	auto& child = children.front();

	if (!running) {
		child->initialize();
		running = true;
	}

	child->execute();

	if (child->isFinished()) {
		child->end(false);
		running = false;
	}
}

void RepeatCommand::end(bool interrupted) {
	if (running) {
		children.front()->end(interrupted);
	}

	running = false;
}
