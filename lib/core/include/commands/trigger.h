#pragma once

#include "scheduler.h"
#include "event_loop.h"

class Trigger {
	private:
		std::function<bool()> condition;
		EventLoop* event_loop;
	public:
		Trigger(std::function<bool()> condition, EventLoop* event_loop): condition(std::move(condition)), event_loop(event_loop) {}
		explicit Trigger(std::function<bool()> condition): condition(std::move(condition)) {
			event_loop = Scheduler::getEventLoop();
		}

		Trigger& onChange(Command* command);
		Trigger& onTrue(Command* command);
		Trigger& onFalse(Command* command);
		Trigger& whileTrue(Command* command);
		Trigger& whileFalse(Command* command);
		Trigger& toggleOnTrue(Command* command);
		Trigger& toggleOnFalse(Command* command);
};
