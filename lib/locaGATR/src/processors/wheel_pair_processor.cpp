// wheel_pair_processor.cpp

#include "locagatr/processors/wheel_pair_processor.h"

#include <cstring>

namespace locagatr
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

bool named(const TrackingWheel& wheel) {
    return wheel.name != nullptr && std::strlen(wheel.name) > 0;
}

} // namespace

bool WheelPairProcessor::begin() {
    const TrackingWheel& left  = config_.left;
    const TrackingWheel& right = config_.right;
    return named(left) && named(right) && left.axis == Axis::kForward &&
           right.axis == Axis::kForward && left.offset != right.offset;
}

// A forward wheel rolls (forward - offset * turn), so the difference of two is
// (right offset - left offset) * turn.
void WheelPairProcessor::process(const SensorMap&, MotionMap& motion) {
    const Measurement* left  = motion.find(config_.left.name);
    const Measurement* right = motion.find(config_.right.name);
    if (left == nullptr || right == nullptr || !left->forward || !right->forward) {
        return;
    }
    const double turn =
        (*left->forward - *right->forward) / (config_.right.offset - config_.left.offset);
    if (Measurement* m = motion.add("wheel pair")) {
        m->yaw = turn * 180.0 / kPi;
    }
}

} // namespace locagatr
