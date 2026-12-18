#pragma once

#include "commands.h"
#include "parallel_command_group.h"

class ParallelDeadlineGroup: public ParallelCommandGroup {
	public:
		explicit ParallelDeadlineGroup(CommandPtr deadline, commands::CommandList children);
};
