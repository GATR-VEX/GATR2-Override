#pragma once

#include <functional>

#include "command_ptr.h"
class Subsystem;
class Command;

enum class CommandCancelBehavior {
	kCancelIncoming,
	kCancelRunning
};

class Command {
	public:
		virtual void initialize() {};
		virtual void execute() {};
		virtual bool isFinished() {
			return false;
		}

		virtual void end(bool interrupted) {}
		virtual std::vector<Subsystem*> getRequirements() {
			return {}; 
		}

		virtual CommandCancelBehavior getCancelBehavior() {
			return CommandCancelBehavior::kCancelRunning;
		}

		void schedule();
		void cancel();
		bool scheduled() const;

		CommandPtr andThen(CommandPtr other);
		CommandPtr withTimeout(double timeout_seconds);
		CommandPtr until(std::function<bool()> condition);
		CommandPtr with(CommandPtr other);
		CommandPtr race(CommandPtr other);
		CommandPtr repeatedly();
		CommandPtr asProxy();

		virtual ~Command() = default;
};
