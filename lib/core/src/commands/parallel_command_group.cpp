#include <algorithm>

#include "commands/parallel_command_group.h"

ParallelCommandGroup::ParallelCommandGroup(commands::CommandList children) : ParallelCommandGroup(std::move(children), Finish::All) {}
ParallelCommandGroup::ParallelCommandGroup(commands::CommandList children, Finish finish) : 
	CommandGroup(std::move(children), true),
    finish(finish),
    running(this->children.size(), false) {}

void ParallelCommandGroup::initialize() {
    done = children.empty();

    for (std::size_t i = 0; i < children.size(); ++i) {
        running[i] = true;
        children[i]->initialize();
    }
}

void ParallelCommandGroup::execute() {
    if (done) return;

    for (std::size_t i = 0; i < children.size(); ++i) {
        if (!running[i]) continue;

        auto& child = children[i];

        child->execute();

        if (child->isFinished()) {
            child->end(false);
            running[i] = false;

            if (finish == Finish::Any || (finish == Finish::Deadline && i == 0)) {
                done = true;
            }
        }
    }

    if (std::none_of(running.begin(), running.end(), [](bool active) {
    	return active;
    })) {
        done = true;
    }
}

void ParallelCommandGroup::end(bool) {
    for (std::size_t i = 0; i < children.size(); ++i) {
        if (running[i]) {
            children[i]->end(true);
            running[i] = false;
        }
    }

    done = true;
}

bool ParallelCommandGroup::isFinished() {
    return done;
}
