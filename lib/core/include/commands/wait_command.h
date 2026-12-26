#pragma once

#include <cstdint>

#include "command.h"

class WaitCommand: public Command {
	private:
		std::uint32_t start = 0;
		std::uint32_t duration;
	public:
		explicit WaitCommand(double seconds);

		void initialize() override;
		bool isFinished() override;
};
