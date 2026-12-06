// report_gtest.cpp

#include "locagatr/report.h"

#include <gtest/gtest.h>

#include <cstdio>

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

TEST(Report, SaysWhatRunsFailedAndIsOff) {
    Named             imu("VEX IMU"), board("control board"), motors("motor encoders");
    NamedProcessor    processor;
    OdometryEstimator odometry(OdometryEstimator::Config{});
    Config            c;
    c.sources    = {{&imu, true}, {&board, true}, {&motors, false}};
    c.processors = {{&processor, true}};
    c.estimator  = &odometry;

    Status s;
    s.sources_running    = 0b001; // the board failed to begin
    s.processors_running = 0b1;
    s.estimator_running  = true;
    s.estimate.missing   = "sideways";
    Measurement* m       = s.motion.add("IMU");
    m->yaw               = 91.2;
    s.estimate.pose.x    = 12.5;
    EXPECT_TRUE(has(describe(c, s), "port not open"));
    s.sensors.board.port_open = true;

    const std::string text = describe(c, s);
    EXPECT_TRUE(has(text, "VEX IMU: ok | control board: FAILED | motor encoders: off")) << text;
    EXPECT_TRUE(has(text, "processors  IMU: ok")) << text;
    EXPECT_TRUE(has(text, "estimator   odometry: waiting for \"sideways\"")) << text;
    EXPECT_TRUE(has(text, "not streaming")) << text;
    EXPECT_TRUE(has(text, "IMU yaw 91.2")) << text;
    EXPECT_TRUE(has(text, "x 12.50")) << text;
}

TEST(Report, EstimatorStates) {
    Status s;
    EXPECT_TRUE(has(describe(Config{}, s), "none: FAILED"));

    OdometryEstimator odometry(OdometryEstimator::Config{});
    Config            c;
    c.estimator = &odometry;
    EXPECT_TRUE(has(describe(c, s), "odometry: FAILED"));
    s.estimator_running = true;
    EXPECT_TRUE(has(describe(c, s), "odometry: not tracking"));
    s.estimate.tracking = true;
    EXPECT_TRUE(has(describe(c, s), "odometry: tracking"));
}

TEST(Report, LogStates) {
    const Config c;
    Status       s;
    EXPECT_TRUE(has(describe(c, s), "log         off\n"));
    s.log.error = "no SD card";
    EXPECT_TRUE(has(describe(c, s), "log         FAILED: no SD card\n"));
    s.log.error   = nullptr;
    s.log.writing = true;
    std::snprintf(s.log.file, sizeof s.log.file, "run007.csv");
    s.log.rows    = 1234;
    s.log.dropped = 2;
    EXPECT_TRUE(has(describe(c, s), "log         writing, /usd/run007.csv, 1234 rows, 2 dropped"));
    s.log.writing = false;
    EXPECT_TRUE(has(describe(c, s), "log         stopped, /usd/run007.csv, 1234 rows"));
    s.log.error = "a write failed";
    EXPECT_TRUE(has(describe(c, s), "log         FAILED: a write failed, /usd/run007.csv"));
}

} // namespace
} // namespace locagatr
