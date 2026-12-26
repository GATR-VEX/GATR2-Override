#include "commands/event_loop.h"

void EventLoop::poll() {
    for (auto& binding : bindings) {
        binding();
    }
}

void EventLoop::bind(std::function<void()> binding) {
    bindings.emplace_back(std::move(binding));
}

void EventLoop::clear() {
    bindings.clear();
}