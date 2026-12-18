#pragma once

#include <deque>
#include <memory>
#include <unordered_map>
#include <vector>

#include "command.h"
#include "command_ptr.h"
#include "subsystem.h"
#include "event_loop.h"

class Scheduler {
	private:
		using Handle = std::shared_ptr<Command>;

		enum class RequestType {
			Schedule,
			Cancel,
			CancelAll
		};

		struct Request {
			RequestType type;
			Handle command{};
		};

		std::unordered_map<Subsystem*, Handle> subsystems;
		std::unordered_map<Subsystem*, Command*> requirements;
		std::vector<Handle> scheduled_commands;
		std::deque<Request> requests;

		EventLoop teleop_event_loop{};
		EventLoop event_loop{};

		bool in_run_loop = false;

		Scheduler() = default;
		Scheduler(const Scheduler&) = delete;
		Scheduler& operator=(const Scheduler&) = delete;

		friend class Trigger;
		friend class ProxyCommand;

		static Handle retain(Command* command);
		static bool setDefaultHandle(Subsystem* subsystem, Handle command);

		void submit(Request request);
		void processRequests();

		void scheduleNow(Handle command);
		void finishNow(Command* command, bool interrupted);
		void cancelAllNow();
		static void cancelProxy(Command* command);
	public:
		static Scheduler& getInstance();
		static void registerSubsystem(Subsystem* subsystem);
		static void registerSubsystem(Subsystem* subsystem, Command* default_command);
		static void registerSubsystem(Subsystem* subsystem, CommandPtr default_command);

		static bool setDefaultCommand(Subsystem* subsystem, Command* command);
		static bool setDefaultCommand(Subsystem* subsystem, CommandPtr command);
		static Command* getDefaultCommand(Subsystem* subsystem);
		static Command* getRequiring(Subsystem* subsystem);

		static void schedule(Command* command);
		static void schedule(CommandPtr command);
		static bool scheduledOrPending(const Command* command);

		static void cancel(Command* command);
		static void cancelAll();

		static bool scheduled(const Command* command);

		static EventLoop* getEventLoop();
		static EventLoop* getTeleopEventLoop();

		static void run();
};
