#include "commands/commands.h"

#include <cstdio>
#include <utility>

namespace commands {
    CommandPtr none() {
        return runOnce([] {});
    }

    CommandPtr idle(Requirements requirements) {
        return run([] {}, std::move(requirements));
    }

    CommandPtr print(std::string message) {
        return runOnce([message = std::move(message)] {
            std::printf("%s\n", message.c_str());
        });
    }
}
