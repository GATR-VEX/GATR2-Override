// odometry_estimator.cpp

#include "locagatr/estimators/odometry_estimator.h"

#include <cmath>

namespace locagatr
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double radians(double degrees) { return degrees * kPi / 180.0; }
double degrees(double radians) { return radians * 180.0 / kPi; }

constexpr double kWeightSumTolerance = 1e-6;

// No weights, or every one above 0 and summing to 1.
bool validWeights(const OdometryEstimator::WeightedInputs& inputs) {
    if (inputs.size() > kMaxMeasurements) {
        return false;
    }
    std::size_t weighted = 0;
    double      sum      = 0;
    for (const auto& input : inputs) {
        if (input.name == nullptr) {
            return false;
        }
        if (input.weight) {
            if (!std::isfinite(*input.weight) || *input.weight <= 0) {
                return false;
            }
            ++weighted;
            sum += *input.weight;
        }
    }
    const bool all_weighted = weighted == inputs.size();
    return weighted == 0 || (all_weighted && std::abs(sum - 1.0) <= kWeightSumTolerance);
}

// The first named measurement with this field set.
const Measurement* firstWith(const MotionMap& motion, const OdometryEstimator::Inputs& names,
                             Reading Measurement::*field) {
    for (const auto* name : names) {
        const auto* m = motion.find(name);
        if (m != nullptr && (m->*field).has_value()) {
            return m;
        }
    }
    return nullptr;
}

// Weighted mean of each input's change since last, offset turn included.
double meanChange(const OdometryEstimator::WeightedInputs& inputs,
                  const OdometryEstimator::PerInput& now, const OdometryEstimator::PerInput& last,
                  const OdometryEstimator::PerInput& offset, double turn_sign, double turn) {
    double sum = 0;
    for (std::size_t i = 0; i < inputs.size(); ++i) {
        const double share = inputs[i].weight.value_or(1.0 / inputs.size());
        sum += share * (now[i] - last[i] + turn_sign * offset[i] * turn);
    }
    return sum;
}

} // namespace

// Rotates the motion by the heading halfway through the turn, then shortens it
// from the arc to its chord.
Pose advance(const Pose& pose, const BodyMotion& motion) {
    const double half  = radians(motion.turn) / 2;
    const double chord = std::fabs(half) < 1e-6 ? 1.0 - half * half / 6.0 : std::sin(half) / half;
    const double mid   = radians(pose.heading) + half;

    auto next    = pose;
    next.x       = pose.x + chord * (motion.forward * std::cos(mid) - motion.left * std::sin(mid));
    next.y       = pose.y + chord * (motion.forward * std::sin(mid) + motion.left * std::cos(mid));
    next.heading = std::fmod(pose.heading + motion.turn, 360.0);
    if (next.heading < 0) {
        next.heading += 360.0;
    }
    return next;
}

bool OdometryEstimator::begin() {
    return validWeights(config_.forward) && validWeights(config_.lateral) &&
           config_.heading.size() <= kMaxMeasurements &&
           (!config_.forward.empty() || !config_.lateral.empty() || !config_.heading.empty());
}

// The forward and lateral totals, or nullopt and the missing name.
std::optional<OdometryEstimator::Totals> OdometryEstimator::read(const MotionMap& motion,
                                                                 const char*&     missing) const {
    Totals t;
    for (std::size_t i = 0; i < config_.forward.size(); ++i) {
        const auto* m = motion.find(config_.forward[i].name);
        if (m == nullptr || !m->forward) {
            missing = config_.forward[i].name;
            return std::nullopt;
        }
        t.forward[i]        = *m->forward;
        t.forward_offset[i] = m->offset;
    }
    for (std::size_t i = 0; i < config_.lateral.size(); ++i) {
        const auto* m = motion.find(config_.lateral[i].name);
        if (m == nullptr || !m->lateral) {
            missing = config_.lateral[i].name;
            return std::nullopt;
        }
        t.lateral[i]        = *m->lateral;
        t.lateral_offset[i] = m->offset;
    }
    return t;
}

// Turns by the change of the first heading source with a reading now and last
// tick, so a switch between sources never jumps or drops a tick.
void OdometryEstimator::updateHeading(const MotionMap& motion, Estimate& e) {
    PerInputReading now{};
    bool            any = false;
    for (std::size_t i = 0; i < config_.heading.size(); ++i) {
        const auto* m = motion.find(config_.heading[i]);
        if (m != nullptr && m->yaw) {
            now[i] = radians(*m->yaw);
            any    = true;
        }
    }
    if (!any && !config_.heading.empty()) {
        e.missing = config_.heading.front();
    }
    for (std::size_t i = 0; i < config_.heading.size(); ++i) {
        if (now[i] && heading_last_[i]) {
            heading_ += *now[i] - *heading_last_[i];
            break;
        }
    }
    heading_last_ = now;
}

Estimate OdometryEstimator::update(const MotionMap& motion, const SensorMap&) {
    Estimate e;
    updateHeading(motion, e);

    if (const Measurement* m = firstWith(motion, config_.pitch, &Measurement::pitch)) {
        pitch_ = *m->pitch;
    }
    if (const Measurement* m = firstWith(motion, config_.roll, &Measurement::roll)) {
        roll_ = *m->roll;
    }

    // Translation.
    const auto now = read(motion, e.missing);
    if (now) {
        if (last_) {
            // Off-center wheels roll on a turn: left of center backward, ahead of
            // center left.
            const double turn    = heading_ - advanced_at_;
            const double forward = meanChange(config_.forward, now->forward, last_->forward,
                                              now->forward_offset, 1.0, turn);
            const double left    = meanChange(config_.lateral, now->lateral, last_->lateral,
                                              now->lateral_offset, -1.0, turn);

            e.motion = BodyMotion{forward, left, degrees(turn)};
            Pose from;
            from.x        = x_;
            from.y        = y_;
            from.heading  = degrees(advanced_at_);
            const auto to = advance(from, e.motion);
            x_            = to.x;
            y_            = to.y;
        }
        last_        = now;
        advanced_at_ = heading_;
        e.tracking   = true;
    }

    double heading = std::fmod(degrees(heading_), 360.0);
    if (heading < 0) {
        heading += 360.0;
    }
    e.pose = Pose{x_, y_, heading, pitch_, roll_};
    return e;
}

void OdometryEstimator::setPose(const Pose& pose) {
    x_           = pose.x;
    y_           = pose.y;
    heading_     = radians(pose.heading);
    advanced_at_ = heading_;
}

} // namespace locagatr
