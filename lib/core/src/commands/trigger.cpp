#include "commands/trigger.h"

Trigger& Trigger::onChange(Command* command) {
	event_loop->bind([condition = condition, previous = condition(), command]() mutable {
		bool current = condition();

		if (previous != current) {
			command->schedule();
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::onTrue(Command* command) {
	event_loop->bind([condition = condition, previous = condition(), command]() mutable {
		bool current = condition();

		if (!previous && current) {
			command->schedule();
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::onFalse(Command* command) {
	event_loop->bind([condition = condition, previous = condition(), command]() mutable {
		bool current = condition();

		if (previous && !current) {
			command->schedule();
		}

		previous = current;
	});

	return *this;
}

Trigger& Trigger::whileTrue(Command* command) {
	event_loop->bind([condition = condition, previous = condition(), command]() mutable {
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

Trigger& Trigger::whileFalse(Command* command) {
	event_loop->bind([condition = condition, previous = condition(), command]() mutable {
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

Trigger& Trigger::toggleOnTrue(Command *command) {
	event_loop->bind([condition = condition, previous = condition(), command]() mutable {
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

Trigger& Trigger::toggleOnFalse(Command* command) {
	event_loop->bind([condition = condition, previous = condition(), command]() mutable {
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
