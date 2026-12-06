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

    // forward, lateral: weighted mean. No weights: equal shares. Otherwise
    // every one has a weight above 0, and they sum to 1.
    // heading, pitch, roll: the first with a reading.
    // pitch, roll: passed through.
    struct Config {
        std::vector<Weighted>    forward;
        std::vector<Weighted>    lateral;
        std::vector<const char*> heading;
        std::vector<const char*> pitch;
        std::vector<const char*> roll;
    };

    explicit OdometryEstimator(const Config& config) : config_(config) {}

    const char* name() const override { return "odometry"; }
    bool        begin() override;
    Estimate    update(const MotionMap& motion, const SensorMap& sensors) override;
    void        setPose(const Pose& pose) override;

  private:
    // Per input: the total and the wheel offset.
    struct Totals {
        std::array<double, kMaxMeasurements> forward{};
        std::array<double, kMaxMeasurements> forward_offset{};
        std::array<double, kMaxMeasurements> lateral{};
        std::array<double, kMaxMeasurements> lateral_offset{};
    };

    std::optional<Totals> read(const MotionMap& motion, const char*& missing) const;
    void                  updateHeading(const MotionMap& motion, Estimate& e);

    Config                                              config_;
    std::optional<Totals>                               last_;
    std::array<std::optional<double>, kMaxMeasurements> heading_last_{}; // rad, per source
    double                                              x_           = 0;
    double                                              y_           = 0;
    double                                              heading_     = 0; // rad, unwrapped
    double                                              advanced_at_ = 0; // rad, at the last move
    double                                              pitch_       = 0;
    double                                              roll_        = 0;
};

} // namespace locagatr
