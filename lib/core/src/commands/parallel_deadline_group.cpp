#include "commands/parallel_deadline_group.h"

namespace {
	commands::CommandList prepend(CommandPtr first, commands::CommandList rest) {
        rest.insert(rest.begin(), std::move(first));
        return rest;
    }
}

ParallelDeadlineGroup::ParallelDeadlineGroup(CommandPtr deadline, commands::CommandList children): ParallelCommandGroup(prepend(std::move(deadline), std::move(children)), Finish::Deadline) {}
