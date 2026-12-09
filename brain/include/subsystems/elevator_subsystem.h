#pragma once

#include <cstdint>
#include <optional>

#include "api.h"
#include "subsystems/subsystem.h"

namespace subsystems
{

class ElevatorSubsystem : public Subsystem {
  public:
    struct Config {
        Ports        left_ports;
        Ports        right_ports;
        std::int32_t speed = 127; // rpm
    };

    explicit ElevatorSubsystem(const Config& config);

    void initialize() override;
    void handleInput(const ControllerState& input) override;
    void periodic() override;

    void setPosition(double degrees);
    void moveBy(double degrees); // from where the lift is now
    void zero();                 // lower, settle, then tare

  private:
    enum class Zeroing { kIdle, kLowering, kTensioning };

    // Helpers, only periodic() calls them. Each makes the PROS call of the
    // same name on both sides.
    void moveAbsolute(double degrees);
    void moveRelative(double degrees);
    void move(std::int32_t power); // -127 to 127
    void tare();

    void stepZeroing();
    bool isLowered() const;

    Config           config_;
    pros::MotorGroup left_motors_;
    pros::MotorGroup right_motors_;

    // Set by commands, carried out and cleared by periodic().
    bool                  zero_requested_ = false;
    std::optional<double> position_;
    std::optional<double> move_by_;

    Zeroing       zeroing_       = Zeroing::kIdle;
    std::uint32_t step_start_ms_ = 0;
};

extern ElevatorSubsystem elevator; // in subsystem.cpp

} // namespace subsystems
