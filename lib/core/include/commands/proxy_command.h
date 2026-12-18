#pragma once

#include "command.h"
#include "command_ptr.h"

class ProxyCommand: public Command {
	private: 
		std::shared_ptr<Command> child;
	public:
		explicit ProxyCommand(CommandPtr command);

		void initialize() override;
		void end(bool interrupted) override;
		bool isFinished() override;
};
