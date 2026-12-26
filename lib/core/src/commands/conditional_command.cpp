#include "commands/conditional_command.h"

ConditionalCommand::ConditionalCommand(CommandPtr on_true, CommandPtr on_false, commands::Condition condition): SelectCommand(
	[condition = std::move(condition)] {
		return condition() ? 0u : 1u;
	},
	commands::detail::makeCommandList(std::move(on_true), std::move(on_false))
) {}
