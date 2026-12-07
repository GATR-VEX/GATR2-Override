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
    s.estimate.pose.x  = 12.5;
    s.motion.add("IMU").yaw = 91.2;
    EXPECT_TRUE(has(describe(c, s), "board no port"));
    EXPECT_TRUE(has(describe(c, s), "no encoder counts"));
    EXPECT_TRUE(has(describe(c, s), "no imu"));
    s.sensors.board.port_open   = true;
    s.sensors.encoder_counts[0] = 1234;
    s.sensors.encoder_counts[2] = -87;
    ImuSample sample;
    sample.rotation             = 91.2;
    sample.pitch                = 0.4;
    sample.roll                 = -0.1;
    s.sensors.imu               = sample;
    s.velocity                  = Velocity{24.0, -1.5, 5.25};

    const std::string text = describe(c, s);
    EXPECT_TRUE(has(text, "x 12.50")) << text;
    EXPECT_TRUE(has(text, "speed fwd 24.0  left -1.5  turn 5.2")) << text;
    EXPECT_TRUE(has(text, "odometry waiting for sideways")) << text;
    EXPECT_TRUE(has(text, "board silent")) << text;
    EXPECT_TRUE(has(text, "TW0 1234  TW2 -87\n")) << text;
    EXPECT_TRUE(has(text, "imu 91.2  pitch 0.4  roll -0.1")) << text;
    EXPECT_TRUE(has(text, "IMU yaw 91.2")) << text;
}

TEST(Report, FitsTheBrainScreen) {
    Status s;
    s.sensors.board.port_open = true;
    s.sensors.board.fresh     = true;
    s.sensors.board.frames    = 123456;
    for (auto& count : s.sensors.encoder_counts) {
        count = -1234567;
    }
    s.motion.add("sideways_tracking_wheel").lateral = -1234.56;
    s.velocity                                     = Velocity{-123.4, -123.4, -1234.5};
    const auto  text  = describe(Config{}, s);
    std::size_t start = 0;
    while (start < text.size()) {
        const auto end  = text.find('\n', start);
        const auto line = text.substr(start, end - start);
        EXPECT_LE(line.size(), static_cast<std::size_t>(kReportWidth)) << line;
        start = end + 1;
    }
}

TEST(Report, EstimatorStates) {
    Status s;
    EXPECT_TRUE(has(describe(Config{}, s), "no estimator"));

    OdometryEstimator odometry(OdometryEstimator::Config{});
    Config            c;
    c.estimator = &odometry;
    EXPECT_TRUE(has(describe(c, s), "odometry not tracking"));
    s.estimate.tracking = true;
    EXPECT_TRUE(has(describe(c, s), "odometry tracking"));
}

} // namespace
} // namespace locagatr
