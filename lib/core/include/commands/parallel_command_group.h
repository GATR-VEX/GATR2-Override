#pragma once

#include "commands.h"
#include "command_group.h"

class ParallelCommandGroup: public CommandGroup {
	protected:
		enum class Finish {
			All,
			Any,
			Deadline
		};

		ParallelCommandGroup(commands::CommandList children, Finish finish);
	private:
		Finish finish;
		std::vector<bool> running;
		bool done = false;
	public:
		explicit ParallelCommandGroup(commands::CommandList children);

		void initialize() override;
		void execute() override;
		void end(bool interrupted) override;
		bool isFinished() override;
};
