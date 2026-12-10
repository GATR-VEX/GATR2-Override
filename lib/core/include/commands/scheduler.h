#pragma once

#include <cassert>
#include <unordered_map>
#include <optional>

#include "command.h"
#include "subsystem.h"
#include "event_loop.h"

class Scheduler {
	private:
		std::unordered_map<Subsystem*, Command*> subsystems;
		std::unordered_map<Subsystem*, Command*> requirements;
		std::vector<Command*> scheduled_commands;

		EventLoop teleop_event_loop{};
		EventLoop event_loop{};

		bool inRunLoop = false;

		std::vector<Command*> to_schedule;
		std::vector<Command*> to_cancel;

		Scheduler() = default;
	public:
		static Scheduler& getInstance();
		static void registerSubsystem(Subsystem* subsystem);
		static void registerSubsystem(Subsystem* subsystem, Command* default_command);
		static void schedule(Command* command);
		static std::optional<Command*> getRequiring(Subsystem* subsystem);
		static void setDefualtCommand(Subsystem* subsystem, Command* command);
		static Command* getDefaultCommand(Subsystem* subsystem);
		static void run();
		static bool scheduled(const Command* command);
		static EventLoop* getEventLoop();
		static EventLoop* getTeleopEventLoop();
		static void cancel(Command* command);
		static void cancelAll();
};
