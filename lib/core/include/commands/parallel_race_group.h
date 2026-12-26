#pragma once

#include "commands.h"
#include "parallel_command_group.h"

class ParallelRaceGroup: public ParallelCommandGroup {
	public:
		explicit ParallelRaceGroup(commands::CommandList children);
};
