#pragma once

#include "command.h"
#include "commands.h"

class DeferredCommand: public Command {
	private:
		commands::Supplier supplier;
		commands::Requirements requirements;

		CommandPtr child{nullptr};
	public:
		DeferredCommand(commands::Supplier supplier, commands::Requirements requirements);

		void initialize() override;
		void execute() override;
		void end(bool interrupted) override;
		bool isFinished() override;

		commands::Requirements getRequirements() override;
};
