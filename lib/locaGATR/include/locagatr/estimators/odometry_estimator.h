// odometry_estimator.h
// Dead reckoning: forward and lateral travel, turned by the heading, added to
// x and y. Waits for every forward and lateral measurement, then takes the
// whole change.

#pragma once
#include <array>
#include <cstddef>
#include <vector>

#include "locagatr/estimators/estimator.h"

namespace locagatr
{

class OdometryEstimator : public Estimator {
  public:
    // A measurement by name and its share of the mean.
    struct Weighted {
        Weighted(const char* name) : name(name) {}
        Weighted(const char* name, double weight) : name(name), weight(weight) {}
        const char*           name;
        std::optional<double> weight; // none: an equal share
    };

    using WeightedInputs = std::vector<Weighted>;    // in list order
    using Inputs         = std::vector<const char*>; // measurement names, in list order

    // One value per input, by its place in the list.
    using PerInput        = std::array<double, kMaxMeasurements>;
    using PerInputReading = std::array<Reading, kMaxMeasurements>;

    // forward, lateral: weighted mean. No weights: equal shares. Otherwise
    // every one has a weight above 0, and they sum to 1.
    // heading, pitch, roll: the first with a reading.
    // pitch, roll: passed through.
    struct Config {
        WeightedInputs forward;
        WeightedInputs lateral;
        Inputs         heading;
        Inputs         pitch;
        Inputs         roll;
    };

    explicit OdometryEstimator(const Config& config) : config_(config) {}

    const char* name() const override { return "odometry"; }
    bool        begin() override;
    Estimate    update(const MotionMap& motion, const SensorMap& sensors) override;
    void        setPose(const Pose& pose) override;

  private:
    // Per input: the total and the wheel offset.
    struct Totals {
        PerInput forward{};
        PerInput forward_offset{};
        PerInput lateral{};
        PerInput lateral_offset{};
    };

    std::optional<Totals> read(const MotionMap& motion, const char*& missing) const;
    void                  updateHeading(const MotionMap& motion, Estimate& e);

    Config                config_;
    std::optional<Totals> last_;
    PerInputReading       heading_last_{}; // rad
    double                x_           = 0;
    double                y_           = 0;
    double                heading_     = 0; // rad, unwrapped
    double                advanced_at_ = 0; // rad, at the last move
    double                pitch_       = 0;
    double                roll_        = 0;
};

// The pose after this motion, along a constant curvature arc.
Pose advance(const Pose& pose, const BodyMotion& motion);

} // namespace locagatr
