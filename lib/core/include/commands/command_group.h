#pragma once

#include "commands.h"

class CommandGroup: public Command {
	private:
		commands::Requirements requirements;
	protected:
		commands::CommandList children;
		explicit CommandGroup(commands::CommandList children, bool concurrent = false);
	public:
		commands::Requirements getRequirements() override;
		CommandCancelBehavior getCancelBehavior() override;
};
