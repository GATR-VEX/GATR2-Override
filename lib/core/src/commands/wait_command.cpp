#include <cmath>
#include <limits>
#include <cstdlib>

#include "pros/rtos.hpp"
#include "commands/wait_command.h"

WaitCommand::WaitCommand(double seconds) {
	const double ms = std::ceil(seconds * 1000);

	if (!std::isfinite(ms) || seconds < 0 || ms > std::numeric_limits<std::uint32_t>::max()) {
		std::fprintf(stderr, "%s\n", "Invalid construction of WaitCommand");
		std::abort();
	}

	duration = static_cast<std::uint32_t>(ms);
};

void WaitCommand::initialize() {
	start = pros::millis();
}

bool WaitCommand::isFinished() {
	return std::uint32_t(pros::millis() - start) >= duration;
}
