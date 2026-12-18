#include "commands/scheduler.h"
#include "pros/misc.hpp"

#include <iostream>
#include <algorithm>
#include <utility>

Scheduler& Scheduler::getInstance() {
    static Scheduler instance;
    return instance;
}

Scheduler::Handle Scheduler::retain(Command* command) {
    if (!command) {
		std::cout << "Scheduler received a command that is a null pointer. This is probably not intentional?" << std::endl;
		return {};
	};

    if (auto owned = command->weak_from_this().lock()) {
        return owned;
    }

    return Handle(Handle{}, command);
}

void Scheduler::registerSubsystem(Subsystem* subsystem) {
    auto& instance = getInstance();

    if (!subsystem || instance.in_run_loop) return;

    instance.subsystems.try_emplace(subsystem, Handle{});
}

void Scheduler::registerSubsystem(Subsystem* subsystem, Command* default_command) {
    registerSubsystem(subsystem);
    setDefaultCommand(subsystem, default_command);
}

void Scheduler::registerSubsystem(Subsystem* subsystem, CommandPtr default_command) {
    registerSubsystem(subsystem);
    setDefaultCommand(subsystem, std::move(default_command));
}

bool Scheduler::setDefaultHandle(Subsystem* subsystem, Handle command) {
    auto& instance = getInstance();

    if (instance.in_run_loop || !instance.subsystems.contains(subsystem)) {
        return false;
    }

    auto& previous = instance.subsystems.at(subsystem);

    if (previous && scheduledOrPending(previous.get())) {
        return false;
    }

    if (command) {
		if (command->composed) {
			return false;
		}

        const auto required = command->getRequirements();

        if (std::find(required.begin(), required.end(), subsystem) == required.end()) {
            return false;
        }

        for (Subsystem* requirement : required) {
            if (!instance.subsystems.contains(requirement)) {
                return false;
            }
        }
    }

    previous = std::move(command);

    return true;
}

bool Scheduler::setDefaultCommand(Subsystem* subsystem, Command* command) {
    return setDefaultHandle(subsystem, retain(command));
}

bool Scheduler::setDefaultCommand(Subsystem* subsystem, CommandPtr command) {
    return setDefaultHandle(subsystem, std::move(command).share());
}

Command* Scheduler::getDefaultCommand(Subsystem* subsystem) {
    const auto& subsystems = getInstance().subsystems;
    const auto it = subsystems.find(subsystem);

    return it == subsystems.end() ? nullptr : it->second.get();
}

Command* Scheduler::getRequiring(Subsystem* subsystem) {
    const auto& requirements = getInstance().requirements;
    const auto it = requirements.find(subsystem);

    return it == requirements.end() ? nullptr : it->second;
}

bool Scheduler::scheduled(const Command* command) {
    const auto& active = getInstance().scheduled_commands;

    return std::any_of(active.begin(), active.end(), [command](const Handle& entry) {
        return entry.get() == command;
    });
}

EventLoop* Scheduler::getEventLoop() {
    return &getInstance().event_loop;
}

EventLoop* Scheduler::getTeleopEventLoop() {
    return &getInstance().teleop_event_loop;
}

void Scheduler::schedule(Command* command) {
    if (!command) {
		std::cout << "Scheduler received a command that is a null pointer. This is probably not intentional?" << std::endl;
		return;
	}

    getInstance().submit({
		RequestType::Schedule,
        retain(command)
    });
}

void Scheduler::schedule(CommandPtr command) {
    if (!command) return;

    getInstance().submit({
        RequestType::Schedule,
        std::move(command).share()
    });
}

void Scheduler::cancel(Command* command) {
    if (!command) return;

    getInstance().submit({
        RequestType::Cancel,
        retain(command)
    });
}

void Scheduler::cancelAll() {
    getInstance().submit({
        RequestType::CancelAll
    });
}

void Scheduler::submit(Request request) {
    requests.emplace_back(std::move(request));

    if (!in_run_loop) {
        in_run_loop = true;
        processRequests();
        in_run_loop = false;
    }
}

void Scheduler::processRequests() {
    const auto count = requests.size();

    for (std::size_t i = 0; i < count; ++i) {
        Request request = std::move(requests.front());
        requests.pop_front();

        switch (request.type) {
            case RequestType::Schedule:
                scheduleNow(std::move(request.command));
                break;
            case RequestType::Cancel:
                finishNow(request.command.get(), true);
                break;
            case RequestType::CancelAll:
                cancelAllNow();
                break;
        }
    }
}

void Scheduler::scheduleNow(Handle command) {
    if (!command || scheduled(command.get()) || command->composed || pros::competition::is_disabled()) {
        return;
    }

    const auto required = command->getRequirements();
    std::vector<Command*> conflicts;

    for (Subsystem* subsystem : required) {
        if (!subsystems.contains(subsystem)) {
            return;
        }

        Command* owner = getRequiring(subsystem);

        if (!owner) continue;
        if (owner->getCancelBehavior() == CommandCancelBehavior::kCancelIncoming) {
            return;
        }

        if (std::find(conflicts.begin(), conflicts.end(), owner) == conflicts.end()) {
            conflicts.push_back(owner);
        }
    }

    for (Command* conflict : conflicts) {
        finishNow(conflict, true);
    }

    Command* raw = command.get();

    for (Subsystem* subsystem : required) {
        requirements[subsystem] = raw;
    }

    scheduled_commands.emplace_back(std::move(command));

    raw->initialize();
}

bool Scheduler::scheduledOrPending(const Command* command) {
    if (!command) return false;
    if (scheduled(command)) return true;

    const auto& requests = getInstance().requests;

    return std::any_of(requests.begin(), requests.end(), [command](const Request& request) {
        return request.type == RequestType::Schedule && request.command.get() == command;
    });
}

void Scheduler::cancelProxy(Command* command) {
    for (auto& request : getInstance().requests) {
        if (request.type == RequestType::Schedule && request.command.get() == command) {
            request.command.reset();
        }
    }

    if (scheduled(command)) {
        cancel(command);
    }
}

void Scheduler::finishNow(Command* command, bool interrupted) {
    const auto it = std::find_if(scheduled_commands.begin(), scheduled_commands.end(), [command](const Handle& entry) {
        return entry.get() == command;
    });

    if (it == scheduled_commands.end()) return;

    Handle finished = std::move(*it);
    scheduled_commands.erase(it);

    std::erase_if(requirements, [command](const auto& entry) {
        return entry.second == command;
    });

    finished->end(interrupted);
}

void Scheduler::cancelAllNow() {
    while (!scheduled_commands.empty()) {
        finishNow(scheduled_commands.back().get(), true);
    }
}

void Scheduler::run() {
    auto& instance = getInstance();

    if (instance.in_run_loop) return;

    instance.in_run_loop = true;
    instance.processRequests();

    for (const auto& [subsystem, command] : instance.subsystems) {
        subsystem->periodic();
    }

    if (pros::competition::is_disabled()) {
        instance.cancelAllNow();
        instance.processRequests();
        instance.in_run_loop = false;

        return;
    }

    instance.event_loop.poll();

    if (!pros::competition::is_autonomous()) {
        instance.teleop_event_loop.poll();
    }

    instance.processRequests();

    for (std::size_t i = 0; i < instance.scheduled_commands.size();) {
        if (pros::competition::is_disabled()) break;

        auto command = instance.scheduled_commands[i];
        command->execute();

        if (command->isFinished()) {
            instance.finishNow(command.get(), false);
        } else {
            ++i;
        }
    }

    instance.processRequests();

    if (!pros::competition::is_disabled()) {
        for (const auto& [subsystem, command] : instance.subsystems) {
            if (!command || instance.requirements.contains(subsystem)) continue;

            const auto required = command->getRequirements();
            const bool available = std::all_of(required.begin(), required.end(), [](Subsystem* requirement) {
                return Scheduler::getRequiring(requirement) == nullptr;
            });

            if (available) {
                instance.scheduleNow(command);
            }
        }

        instance.processRequests();

        for (const auto& [subsystem, command] : instance.subsystems) {
            if (pros::competition::is_disabled()) break;
            subsystem->periodicAfterScheduler();
        }
    }

    if (pros::competition::is_disabled()) {
        instance.cancelAllNow();
    }

    instance.processRequests();
    instance.in_run_loop = false;
}
