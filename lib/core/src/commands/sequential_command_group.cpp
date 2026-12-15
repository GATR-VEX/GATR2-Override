#include "commands/sequential_command_group.h"

SequentialCommandGroup::SequentialCommandGroup(commands::CommandList children): CommandGroup(std::move(children)) {}

void SequentialCommandGroup::initialize() {
	index = 0;

	if (!children.empty()) {
		children[index]->initialize();
	}
}

void SequentialCommandGroup::execute() {
    if (isFinished()) return;

    auto& child = children[index];

    child->execute();

    if (child->isFinished()) {
        child->end(false);
        ++index;

        if (!isFinished()) {
            children[index]->initialize();
        }
    }
}

void SequentialCommandGroup::end(bool interrupted) {
	if (interrupted && !isFinished()) {
		children[index]->end(true);
	}

	index = children.size();
}

bool SequentialCommandGroup::isFinished() {
	return index >= children.size();
}
