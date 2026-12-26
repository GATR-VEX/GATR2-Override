#pragma once

#include <vector>
#include <memory>

class Subsystem;

enum class CommandCancelBehavior {
	kCancelIncoming,
	kCancelRunning
};

class Command: public std::enable_shared_from_this<Command> {
	private:
		bool composed = false;
		friend class Scheduler;
	protected:
		static void markedComposed(Command& child);
	public:
		Command() = default;
		Command(const Command&) = delete;
		Command& operator=(const Command&) = delete;

		virtual void initialize() {};
		virtual void execute() {};
		virtual bool isFinished() {
			return false;
		}

		virtual void end(bool) {}
		virtual std::vector<Subsystem*> getRequirements() {
			return {}; 
		}

		virtual CommandCancelBehavior getCancelBehavior() {
			return CommandCancelBehavior::kCancelRunning;
		}

		void schedule();
		void cancel();
		bool scheduled() const;

		virtual ~Command() = default;
};
