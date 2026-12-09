#include "subsystems/elevator_subsystem.h"

namespace subsystems
{
namespace
{

// From the old elevator code.
constexpr double        kButtonStep    = 400;  // deg, per A or B press
constexpr double        kZeroLowerTo   = -100; // deg
constexpr double        kZeroReached   = -98;  // deg, both sides, then tension
constexpr std::int32_t  kZeroTension   = 10;   // too weak to move the lift
constexpr std::uint32_t kZeroTensionMs = 1000;

} // namespace

ElevatorSubsystem::ElevatorSubsystem(const Config& config)
    : config_(config), left_motors_(config.left_ports), right_motors_(config.right_ports) {}

void ElevatorSubsystem::initialize() {
    // First motor of each side only, as main set it before; set_brake_mode_all
    // would set all four.
    left_motors_.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    right_motors_.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
}

void ElevatorSubsystem::handleInput(const ControllerState& input) {
    if (input.y.pressed) {
        zero();
    }
    if (input.a.pressed) {
        moveBy(kButtonStep);
    }
    if (input.b.pressed) {
        moveBy(-kButtonStep);
    }
}

void ElevatorSubsystem::periodic() {
    if (zero_requested_) {
        moveAbsolute(kZeroLowerTo);
        zeroing_ = Zeroing::kLowering;
    }
    if (position_) {
        moveAbsolute(*position_);
        zeroing_ = Zeroing::kIdle;
    }
    if (move_by_) {
        moveRelative(*move_by_);
        zeroing_ = Zeroing::kIdle;
    }
    zero_requested_ = false;
    position_.reset();
    move_by_.reset();

    stepZeroing();
}

void ElevatorSubsystem::setPosition(double degrees) { position_ = degrees; }

void ElevatorSubsystem::moveBy(double degrees) { move_by_ = degrees; }

void ElevatorSubsystem::zero() { zero_requested_ = true; }

void ElevatorSubsystem::moveAbsolute(double degrees) {
    left_motors_.move_absolute(degrees, config_.speed);
    right_motors_.move_absolute(degrees, config_.speed);
}

void ElevatorSubsystem::moveRelative(double degrees) {
    left_motors_.move_relative(degrees, config_.speed);
    right_motors_.move_relative(degrees, config_.speed);
}

void ElevatorSubsystem::move(std::int32_t power) {
    left_motors_.move(power);
    right_motors_.move(power);
}

void ElevatorSubsystem::tare() {
    left_motors_.tare_position_all();
    right_motors_.tare_position_all();
}

void ElevatorSubsystem::stepZeroing() {
    switch (zeroing_) {
    case Zeroing::kIdle:
        break;

    case Zeroing::kLowering:
        // No timeout yet: a lift that stops above kZeroReached stays here.
        if (isLowered()) {
            move(kZeroTension);
            step_start_ms_ = pros::millis();
            zeroing_       = Zeroing::kTensioning;
        }
        break;

    case Zeroing::kTensioning:
        if (pros::millis() - step_start_ms_ >= kZeroTensionMs) {
            move(0);
            tare();
            zeroing_ = Zeroing::kIdle;
        }
        break;
    }
}

bool ElevatorSubsystem::isLowered() const {
    return left_motors_.get_position() <= kZeroReached &&
           right_motors_.get_position() <= kZeroReached;
}

} // namespace subsystems
