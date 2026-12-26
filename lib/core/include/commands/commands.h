#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <concepts>
#include <functional>
#include <string>
#include <utility>
#include <vector>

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
    CommandPtr runEnd(Action run, Action end, Requirements requirements = {});
    CommandPtr startEnd(Action start, Action end, Requirements requirements = {});
    CommandPtr startRun(Action start, Action run, Requirements requirements = {});
    CommandPtr print(std::string message);
    CommandPtr waitSeconds(double seconds);
    CommandPtr waitUntil(Condition condition);
    CommandPtr either(CommandPtr on_true, CommandPtr on_false, Condition condition);

	namespace detail {
        template<typename... Args>
        requires (std::constructible_from<CommandPtr, Args&&> && ...)
        CommandList makeCommandList(Args&&... args) {
            CommandList result;

            result.reserve(sizeof...(args));
            (result.emplace_back(std::forward<Args>(args)), ...);

            return result;
        }

		CommandPtr selectByIndex(std::function<std::size_t()> selector, CommandList commands);
    }

    template<typename Key>
	CommandPtr select(std::function<Key()> selector, std::vector<std::pair<Key, CommandPtr>> choices) {
    	std::vector<Key> keys;
    	CommandList children;

    	keys.reserve(choices.size());
    	children.reserve(choices.size());

    	for (auto& [key, command] : choices) {
        	if (std::find(keys.begin(), keys.end(), key) != keys.end()) {
            	std::fputs("Duplicate select key\n", stderr);
            	std::abort();
        	}

        	keys.push_back(std::move(key));
        	children.emplace_back(std::move(command));
    	}

    	return detail::selectByIndex([selector = std::move(selector), keys = std::move(keys)] {
            const auto key = selector();
            return static_cast<std::size_t>(
                std::find(keys.begin(), keys.end(), key) - keys.begin());
        }, std::move(children));
	}

    CommandPtr defer(Supplier supplier, Requirements requirements);
    CommandPtr sequence(CommandList commands);
    CommandPtr parallel(CommandList commands);
    CommandPtr race(CommandList commands);
    CommandPtr deadline(CommandPtr deadline, CommandList commands); 

    template<typename... Args>
    requires (std::constructible_from<CommandPtr, Args&&> && ...)
    CommandPtr sequence(Args&&... args) {
        return sequence(detail::makeCommandList(std::forward<Args>(args)...));
    }

    template<typename... Args>
    requires (std::constructible_from<CommandPtr, Args&&> && ...)
    CommandPtr parallel(Args&&... args) {
        return parallel(detail::makeCommandList(std::forward<Args>(args)...));
    }

    template<typename... Args>
    requires (std::constructible_from<CommandPtr, Args&&> && ...)
    CommandPtr race(Args&&... args) {
        return race(detail::makeCommandList(std::forward<Args>(args)...));
    }

    template<typename... Args>
    requires (std::constructible_from<CommandPtr, Args&&> && ...)
    CommandPtr deadline(CommandPtr deadline_command, Args&&... args) {
        return deadline(std::move(deadline_command), detail::makeCommandList(std::forward<Args>(args)...));
    }
}
