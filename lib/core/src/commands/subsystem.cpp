#include "commands/subsystem.h"
#include "commands/commands.h"

#include <utility>

CommandPtr Subsystem::idle() {
    return commands::idle({this});
}

CommandPtr Subsystem::run(std::function<void()> action) {
    return commands::run(std::move(action), {this});
}

CommandPtr Subsystem::runOnce(std::function<void()> action) {
    return commands::runOnce(std::move(action), {this});
}

CommandPtr Subsystem::runEnd(std::function<void()> run, std::function<void()> end) {
    return commands::runEnd(std::move(run), std::move(end), {this});
}

CommandPtr Subsystem::startEnd(std::function<void()> start, std::function<void()> end) {
    return commands::startEnd(std::move(start), std::move(end), {this});
}

CommandPtr Subsystem::startRun(std::function<void()> start, std::function<void()> run) {
    return commands::startRun(std::move(start), std::move(run), {this});
}

CommandPtr Subsystem::defer(std::function<CommandPtr()> supplier) {
    return commands::defer(std::move(supplier), {this});
}
