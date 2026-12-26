#pragma once

#include "commands.h"
#include "command_group.h"

class SelectCommand: public CommandGroup {
	private:
		std::function<std::size_t()> selector;
		Command* selected = nullptr;
	public:
		SelectCommand(std::function<std::size_t()> selector, commands::CommandList children);

		void initialize() override;
		void execute() override;
		void end(bool interrupted) override;
		bool isFinished() override;
};
