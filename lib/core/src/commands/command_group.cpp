#include <algorithm>

#include "commands/command_group.h"

CommandGroup::CommandGroup(commands::CommandList children, bool concurrent) : children(std::move(children)) {
    for (auto& child : this->children) {
        if (!child) {
            std::fprintf(stderr, "Null command!\n");
            std::abort();
        }

        markedComposed(*child.get());
        commands::Requirements unique;

        for (Subsystem* requirement : child->getRequirements()) {
            if (requirement == nullptr) {
                std::fprintf(stderr, "Null subsystem requirement!\n");
                std::abort();
            }

            if (std::find(unique.begin(), unique.end(), requirement) != unique.end()) {
                continue;
            }

            unique.push_back(requirement);

            const bool exists = std::find(requirements.begin(), requirements.end(), requirement) != requirements.end();

            if (concurrent && exists) {
                std::fprintf(stderr, "Parallel commands share a subsystem!\n");
                std::abort();
            }

            if (!exists) {
                requirements.push_back(requirement);
            }
        }
    }
}

commands::Requirements CommandGroup::getRequirements() {
    return requirements;
}

CommandCancelBehavior CommandGroup::getCancelBehavior() {
    for (auto& child : children) {
        if (child->getCancelBehavior() == CommandCancelBehavior::kCancelRunning) {
            return CommandCancelBehavior::kCancelRunning;
        }
    }

    return children.empty() ? CommandCancelBehavior::kCancelRunning : CommandCancelBehavior::kCancelIncoming;
}
