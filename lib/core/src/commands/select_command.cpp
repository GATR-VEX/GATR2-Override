#include "commands/select_command.h"

SelectCommand::SelectCommand(std::function<std::size_t()> selector, commands::CommandList children) : CommandGroup(std::move(children)), selector(std::move(selector)) {
    if (!bool(this->selector)) {
		std::fprintf(stderr, "%s\n", "Missing command selector");
		std::abort();
	}
}

void SelectCommand::initialize() {
    const auto index = selector();

    selected = index < children.size()? children[index].get() : nullptr;

    if (selected) {
        selected->initialize();
    } else {
        std::fputs("No matching command selected\n", stderr);
    }
}

void SelectCommand::execute() {
    if (selected) {
        selected->execute();
    }
}

void SelectCommand::end(bool interrupted) {
    if (selected) {
        selected->end(interrupted);
    }

    selected = nullptr;
}

bool SelectCommand::isFinished() {
    return !selected || selected->isFinished();
}
