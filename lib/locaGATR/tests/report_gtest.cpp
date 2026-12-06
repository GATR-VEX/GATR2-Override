// report_gtest.cpp

#include "locagatr/report.h"

#include <gtest/gtest.h>

#include "locagatr/estimators/odometry_estimator.h"

namespace locagatr
{
namespace
{

struct Named : Source {
    explicit Named(const char* n) : n(n) {}
    const char* name() const override { return n; }
    void        read(SensorMap&) override {}
    const char* n;
};

struct NamedProcessor : Processor {
    const char* name() const override { return "IMU"; }
    void        process(const SensorMap&, MotionMap&) override {}
};

bool has(const std::string& text, const char* part) { return text.find(part) != std::string::npos; }

TEST(Report, SaysWhatItSees) {
    Named             imu("VEX IMU"), board("control board");
    NamedProcessor    processor;
    OdometryEstimator odometry(OdometryEstimator::Config{});
    Config            c;
    c.sources    = {&imu, &board};
    c.processors = {&processor};
    c.estimator  = &odometry;

    Status s;
    s.estimate.missing = "sideways";
    Measurement* m     = s.motion.add("IMU");
    m->yaw             = 91.2;
    s.estimate.pose.x  = 12.5;
    EXPECT_TRUE(has(describe(c, s), "port not open"));
    s.sensors.board.port_open = true;

    const std::string text = describe(c, s);
    EXPECT_TRUE(has(text, "estimator   odometry: waiting for \"sideways\"")) << text;
    EXPECT_TRUE(has(text, "not streaming")) << text;
    EXPECT_TRUE(has(text, "IMU yaw 91.2")) << text;
    EXPECT_TRUE(has(text, "x 12.50")) << text;
}

TEST(Report, EstimatorStates) {
    Status s;
    EXPECT_TRUE(has(describe(Config{}, s), "none: the pose holds"));

    OdometryEstimator odometry(OdometryEstimator::Config{});
    Config            c;
    c.estimator = &odometry;
    EXPECT_TRUE(has(describe(c, s), "odometry: not tracking"));
    s.estimate.tracking = true;
    EXPECT_TRUE(has(describe(c, s), "odometry: tracking"));
}

} // namespace
} // namespace locagatr
