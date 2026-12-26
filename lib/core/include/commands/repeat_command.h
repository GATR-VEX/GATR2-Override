#pragma once

#include "command_group.h"

class RepeatCommand: public CommandGroup {
	private:
		bool running = false;
	public:
		explicit RepeatCommand(CommandPtr child);

		void initialize() override;
		void execute() override;
		void end(bool interrupted) override;
};
