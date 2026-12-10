#pragma once

#include <memory>
#include <functional>

class Command;
class CommandPtr {
	private:
		std::unique_ptr<Command> command;
	public:
		explicit CommandPtr(std::unique_ptr<Command> command);

		CommandPtr(CommandPtr&& other) noexcept;
		CommandPtr& operator=(CommandPtr&& other) noexcept;
		CommandPtr(const CommandPtr&) = delete;
		CommandPtr& operator=(const CommandPtr&) = delete;
		Command* get() const;
		Command* operator->() const;
		explicit operator bool() const;
		
		CommandPtr andThen(CommandPtr other) &&;
		CommandPtr withTimeout(double seconds) &&;
		CommandPtr until(std::function<bool()> condition) &&;
		CommandPtr with(CommandPtr other) &&;
		CommandPtr race(CommandPtr other) &&;
		CommandPtr repeatedly() &&;
		Command asProxy() &&;

		~CommandPtr();
};
