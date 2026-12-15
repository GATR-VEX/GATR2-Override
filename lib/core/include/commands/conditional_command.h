#pragma once

#include "commands.h"
#include "select_command.h"

class ConditionalCommand: public SelectCommand {
	public:
		ConditionalCommand(CommandPtr on_true, CommandPtr on_false, commands::Condition condition);
};
