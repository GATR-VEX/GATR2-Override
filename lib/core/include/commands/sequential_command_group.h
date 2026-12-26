#pragma once

#include "commands.h"
#include "command_group.h"

class SequentialCommandGroup: public CommandGroup {
	private:
		std::size_t index = 0;
	public:
		explicit SequentialCommandGroup(commands::CommandList children);

		void initialize() override;
		void execute() override;
		void end(bool interrupted) override;
		bool isFinished() override;
};
