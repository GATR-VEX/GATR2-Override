#include "commands/parallel_race_group.h"

ParallelRaceGroup::ParallelRaceGroup(commands::CommandList children): ParallelCommandGroup(std::move(children), Finish::Any) {}
