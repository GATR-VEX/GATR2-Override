#pragma once

#include <initializer_list>
#include <functional>
#include <utility>
#include <vector>

class EventLoop {
	private:
		std::vector<std::function<void()>> bindings;
	public:
		EventLoop() = default;
		EventLoop(const std::initializer_list<std::function<void()>> bindings): bindings(bindings) {}
		explicit EventLoop(std::vector<std::function<void()>> bindings): bindings(std::move(bindings)) {}

		void poll();
		void bind(std::function<void()> binding);
		void clear();

		~EventLoop() = default;
};
