#pragma once

#include "commands.h"

class FunctionalCommand: public Command {
	private:
		commands::Action on_init;
	 	commands::Action on_execute;
		std::function<void(bool)> on_end;
		commands::Condition finished;
		commands::Requirements requirements;
	public:
		FunctionalCommand(commands::Action on_init, commands::Action on_execute, std::function<void(bool)> on_end, commands::Condition finished, commands::Requirements requirements = {});

		void initialize() override;
		void execute() override;
		void end(bool interrupted) override;
		bool isFinished() override;
		commands::Requirements getRequirements() override;
};
