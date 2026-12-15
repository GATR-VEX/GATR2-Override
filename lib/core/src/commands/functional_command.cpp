#include "commands/function_command.h"

FunctionalCommand::FunctionalCommand(commands::Action on_init, commands::Action on_execute, std::function<void(bool)> on_end, commands::Condition finished, commands::Requirements requirements) {
	this->on_init = on_init;
	this->on_execute = on_execute;
	this->on_end = on_end;
	this->finished = finished;
	this->requirements = requirements;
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
