#pragma once

#include <functional>

#include "command_ptr.h"

class Subsystem {
	public:
		virtual void periodic() {};
		virtual void periodicAfterScheduler() {};

		CommandPtr idle();
		CommandPtr run(std::function<void()> action);
		CommandPtr runOnce(std::function<void()> action);
		CommandPtr runEnd(std::function<void()> run, std::function<void()> end);
		CommandPtr startEnd(std::function<void()> start, std::function<void()> end);
		CommandPtr startRun(std::function<void()> start, std::function<void()> run);
		CommandPtr defer(std::function<CommandPtr()> supplier);

		virtual ~Subsystem() = default;
};
