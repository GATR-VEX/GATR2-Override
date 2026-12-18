#include <cstdio>
#include <cstdlib>

#include "commands/command.h"
#include "commands/scheduler.h"

void Command::markedComposed(Command& child) {
	if (child.composed || Scheduler::scheduledOrPending(&child)) {
		std::fputs("Cannot schedule a schedued or composed command \n", stderr);
		std::abort();
	}

	child.composed = true;
}

void Command::schedule() {
	Scheduler::schedule(this);
}

void Command::cancel() {
	Scheduler::cancel(this);
}

bool Command::scheduled() const {
	return Scheduler::scheduled(this);
}
