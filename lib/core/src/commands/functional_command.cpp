#include "commands/functional_command.h"

FunctionalCommand::FunctionalCommand(commands::Action on_init, commands::Action on_execute, std::function<void(bool)> on_end, commands::Condition finished, commands::Requirements requirements) {
	this->on_init = std::move(on_init);
	this->on_execute = std::move(on_execute);
	this->on_end = std::move(on_end);
	this->finished = std::move(finished);
	this->requirements = std::move(requirements);
}

void FunctionalCommand::initialize() {
	if (on_init) {
		on_init();
	}
}

void FunctionalCommand::execute() {
	if (on_execute) {
		on_execute();
	}
}

void FunctionalCommand::end(bool interrupted) {
	if (on_end) {
		on_end(interrupted);
	}
}

bool FunctionalCommand::isFinished() {
	return finished && finished();
}

commands::Requirements FunctionalCommand::getRequirements() {
	return requirements;
}
