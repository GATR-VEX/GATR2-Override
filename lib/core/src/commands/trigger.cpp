#include "commands/trigger.h"

Trigger& Trigger::onChange(Command* command) {
	if (!command || !event_loop || !condition) return *this;

	event_loop->bind([condition = condition, previous = condition(), command = Scheduler::retain(command)]() mutable {
		bool current = condition();

		if (previous != current) {
			command->schedule();
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::onChange(CommandPtr command) {
	auto owned = std::move(command).share();
	return onChange(owned.get());
}

Trigger& Trigger::onTrue(Command* command) {
	if (!command || !event_loop || !condition) return *this;

	event_loop->bind([condition = condition, previous = condition(), command = Scheduler::retain(command)]() mutable {
		bool current = condition();

		if (!previous && current) {
			command->schedule();
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::onTrue(CommandPtr command) {
	auto owned = std::move(command).share();
	return onTrue(owned.get());
}

Trigger& Trigger::onFalse(Command* command) {
	if (!command || !event_loop || !condition) return *this;

	event_loop->bind([condition = condition, previous = condition(), command = Scheduler::retain(command)]() mutable {
		bool current = condition();

		if (previous && !current) {
			command->schedule();
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::onFalse(CommandPtr command) {
	auto owned = std::move(command).share();
	return onFalse(owned.get());
}

Trigger& Trigger::whileTrue(Command* command) {
	if (!command || !event_loop || !condition) return *this;

	event_loop->bind([condition = condition, previous = condition(), command = Scheduler::retain(command)]() mutable {
		bool current = condition();

		if (!previous && current) {
			command->schedule();
		} else if (previous && !current) {
			command->cancel();
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::whileTrue(CommandPtr command) {
	auto owned = std::move(command).share();
	return whileTrue(owned.get());
}

Trigger& Trigger::whileFalse(Command* command) {
	if (!command || !event_loop || !condition) return *this;

	event_loop->bind([condition = condition, previous = condition(), command = Scheduler::retain(command)]() mutable {
		bool current = condition();

		if (previous && !current) {
			command->schedule();
		} else if (!previous && current) {
			command->cancel();
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::whileFalse(CommandPtr command) {
	auto owned = std::move(command).share();
	return whileFalse(owned.get());
}

Trigger& Trigger::toggleOnTrue(Command *command) {
	if (!command || !event_loop || !condition) return *this;

	event_loop->bind([condition = condition, previous = condition(), command = Scheduler::retain(command)]() mutable {
		bool current = condition();

		if (!previous && current) {
			if (command->scheduled()) {
				command->cancel();
			} else {
				command->schedule();
			}
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::toggleOnTrue(CommandPtr command) {
	auto owned = std::move(command).share();
	return toggleOnTrue(owned.get());
}

Trigger& Trigger::toggleOnFalse(Command* command) {
	if (!command || !event_loop || !condition) return *this;

	event_loop->bind([condition = condition, previous = condition(), command = Scheduler::retain(command)]() mutable {
		bool current = condition();

		if (previous && !current) {
			if (command->scheduled()) {
				command->cancel();
			} else {
				command->schedule();
			}
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::toggleOnFalse(CommandPtr command) {
	auto owned = std::move(command).share();
	return toggleOnFalse(owned.get());
}
