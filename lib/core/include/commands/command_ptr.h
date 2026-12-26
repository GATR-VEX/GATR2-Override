#pragma once

#include <functional>
#include <memory>

class Command;
class Scheduler;
class Trigger;

class CommandPtr {
	private:
		std::unique_ptr<Command> command;

		friend class Scheduler;
		friend class Trigger;
		friend class ProxyCommand;

		std::shared_ptr<Command> share() &&;
	public:
		explicit CommandPtr(std::unique_ptr<Command> command);

		CommandPtr(CommandPtr&& other) noexcept;
		CommandPtr& operator=(CommandPtr&& other) noexcept;
		CommandPtr(const CommandPtr&) = delete;
		CommandPtr& operator=(const CommandPtr&) = delete;

		Command* get() const &;
		Command* get() const && = delete;
		Command* operator->() const &;
		Command* operator->() const && = delete;

		explicit operator bool() const;
		void schedule() &&;
		
		CommandPtr andThen(CommandPtr other) &&;
		CommandPtr withTimeout(double seconds) &&;
		CommandPtr until(std::function<bool()> condition) &&;
		CommandPtr with(CommandPtr other) &&;
		CommandPtr race(CommandPtr other) &&;
		CommandPtr repeatedly() &&;
		CommandPtr asProxy() &&;

		~CommandPtr();
};
