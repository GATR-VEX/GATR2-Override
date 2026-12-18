#pragma once

#include <functional>
#include <utility>

#include "command_ptr.h"
#include "scheduler.h"
#include "event_loop.h"

class Trigger {
    private:
        std::function<bool()> condition;
        EventLoop* event_loop;

    public:
        Trigger(std::function<bool()> condition, EventLoop* event_loop) : condition(std::move(condition)), event_loop(event_loop) {}
        explicit Trigger(std::function<bool()> condition) : condition(std::move(condition)), event_loop(Scheduler::getEventLoop()) {}

        Trigger& onChange(Command* command);
		Trigger& onChange(CommandPtr command);
        Trigger& onTrue(Command* command);
		Trigger& onTrue(CommandPtr command);
        Trigger& onFalse(Command* command);
		Trigger& onFalse(CommandPtr command);
        Trigger& whileTrue(Command* command);
		Trigger& whileTrue(CommandPtr command);
        Trigger& whileFalse(Command* command);
		Trigger& whileFalse(CommandPtr command);
        Trigger& toggleOnTrue(Command* command);
		Trigger& toggleOnTrue(CommandPtr command);
        Trigger& toggleOnFalse(Command* command);
		Trigger& toggleOnFalse(CommandPtr command);
};
