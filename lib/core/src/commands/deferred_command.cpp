#include <algorithm>

#include "commands/deferred_command.h"

DeferredCommand::DeferredCommand(commands::Supplier supplier, commands::Requirements requirements): supplier(std::move(supplier)), requirements(std::move(requirements)) {
	if (!bool(this->supplier)) {
		std::fprintf(stderr, "%s\n", "Missing deferred command supplier!");
		std::abort();
	}
}

void DeferredCommand::initialize() {
	child = supplier();

	if (!child) {
		std::fputs("Deferred command supplier returned no command :(\n", stderr);
		return;
	}

	for (Subsystem* requirement: child->getRequirements()) {
		if (std::find(requirements.begin(), requirements.end(), requirement) == requirements.end()) {
			std::fputs("Deferred command has undeclared requirements :(\n", stderr);
			child = CommandPtr(nullptr);
			return;
		}
	}

	markedComposed(*child.get());
	child->initialize();
}

void DeferredCommand::execute() {
	if (child) {
		child->execute();
	}
}

void DeferredCommand::end(bool interrupted) {
	if (child) {
		child->end(interrupted);
	}

	child = CommandPtr(nullptr);
}

bool DeferredCommand::isFinished() {
	return !child || child->isFinished();
}

commands::Requirements DeferredCommand::getRequirements() {
	return requirements;
}
