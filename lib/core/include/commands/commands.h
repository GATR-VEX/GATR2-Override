#pragma once

#include <functional>
#include <vector>
#include <utility>

#include "command.h"
#include "command_ptr.h"

namespace commands {
	using Action = std::function<void()>;
	using Condition = std::function<bool()>;
	using Supplier = std::function<CommandPtr()>;
	using CommandList = std::vector<CommandPtr>;
	using Requirements = std::vector<Subsystem*>;

	CommandPtr none();
	CommandPtr idle(Requirements requirements = {});
	CommandPtr run(Action action, Requirements requirements = {});
	CommandPtr runOnce(Action action, Requirements requirements = {});
	CommandPtr runEnd(Action run, Action end, Requirements = {});
	CommandPtr startEnd(Action start, Action end, Requirements = {});
	CommandPtr startRun(Action start, Action run, Requirements = {});
	CommandPtr either(CommandPtr on_true, CommandPtr on_false, Condition condition);

	template<typename Key>
	CommandPtr select(std::function<Key()> selector, std::vector<std::pair<Key, CommandPtr>> commands);
	CommandPtr print(std::string message);

	CommandPtr defer(Supplier supplier, Requirements requirements);
	CommandPtr sequence(CommandList commands);
	CommandPtr parallel(CommandList commands);
	CommandPtr race(CommandList commands);
	CommandPtr deadline(CommandPtr deadline, CommandList commands);

	CommandPtr waitSeconds(double seconds);
	CommandPtr waitUntil(Condition condition);
}
