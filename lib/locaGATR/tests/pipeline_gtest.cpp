// pipeline_gtest.cpp

#include "locagatr/pipeline.h"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace locagatr
{
namespace
{

using Log = std::vector<std::string>;

struct FakeSource : Source {
    FakeSource(Log& log, std::string id, bool starts = true) : log(log), id(id), starts(starts) {}
    const char* name() const override { return id.c_str(); }
    bool        begin() override {
        began = true;
        return starts;
    }
    void read(SensorMap& m) override {
        log.push_back("read " + id);
        m.encoder_counts[0] = 42;
    }
    Log&        log;
    std::string id;
    bool        starts;
    bool        began = false;
};

struct FakeProcessor : Processor {
    FakeProcessor(Log& log, std::string id) : log(log), id(id) {}
    const char* name() const override { return id.c_str(); }
    void        process(const SensorMap& sensors, MotionMap& motion) override {
        log.push_back("process " + id);
        motion.add(id.c_str()).forward = sensors.encoder_counts[0].value_or(0);
    }
    Log&        log;
    std::string id;
};

struct FakeEstimator : Estimator {
    explicit FakeEstimator(Log& log) : log(log) {}
    const char* name() const override { return "fake"; }
    Estimate    update(const MotionMap& motion, const SensorMap&) override {
        log.push_back("estimate");
        Estimate e;
        e.pose = set;
        if (const Measurement* m = motion.find("p1")) {
            e.pose.x = set.x + m->forward.value_or(0);
        }
        return e;
    }
    void setPose(const Pose& pose) override { set = pose; }
    Log& log;
    Pose set;
};

TEST(Pipeline, AcquisitionThenProcessingThenEstimation) {
    Log           log;
    FakeSource    a(log, "a");
    FakeSource    b(log, "b");
    FakeProcessor p1(log, "p1");
    FakeProcessor p2(log, "p2");
    FakeEstimator estimator(log);
    Config        c;
    c.sources    = {&a, &b};
    c.processors = {&p1, &p2};
    c.estimator  = &estimator;
    Pipeline pipeline(c);
    ASSERT_TRUE(pipeline.begin());
    EXPECT_TRUE(a.began && b.began);

    const Tick t = pipeline.tick(0);
    EXPECT_EQ(log, (Log{"read a", "read b", "process p1", "process p2", "estimate"}));
    EXPECT_EQ(t.motion.size(), 2u);
    EXPECT_DOUBLE_EQ(*t.motion.find("p2")->forward, 42);
    EXPECT_EQ(t.motion.find("p3"), nullptr);
    EXPECT_DOUBLE_EQ(t.estimate.pose.x, 42); // the estimator sees what processing made
}

TEST(Pipeline, BeginStopsAtTheFirstFailure) {
    Log           log;
    FakeSource    bad(log, "bad", false);
    FakeSource    good(log, "good");
    FakeEstimator estimator(log);
    Config        c;
    c.sources   = {&bad, &good};
    c.estimator = &estimator;
    Pipeline pipeline(c);
    EXPECT_FALSE(pipeline.begin());
    EXPECT_FALSE(good.began);
}

TEST(Pipeline, NoEstimatorFailsBegin) {
    Pipeline pipeline(Config{});
    EXPECT_FALSE(pipeline.begin());
}

TEST(Pipeline, StartAndSetPoseReachTheEstimator) {
    Log           log;
    FakeEstimator estimator(log);
    Config        c;
    c.estimator    = &estimator;
    c.start_pose.y = 3;
    Pipeline pipeline(c);
    pipeline.begin();
    EXPECT_DOUBLE_EQ(estimator.set.y, 3);
    Pose p;
    p.y = 7;
    pipeline.setPose(p);
    EXPECT_DOUBLE_EQ(pipeline.tick(0).estimate.pose.y, 7);
}

// Returns whatever pose the test gives it.
struct PoseEstimator : Estimator {
    const char* name() const override { return "pose"; }
    Estimate    update(const MotionMap&, const SensorMap&) override {
        Estimate e;
        e.pose = pose;
        return e;
    }
    void setPose(const Pose& p) override { pose = p; }
    Pose pose;
};

TEST(Pipeline, VelocityIsInTheRobotFrame) {
    PoseEstimator estimator;
    Config        c;
    c.estimator = &estimator;
    Pipeline pipeline(c);
    ASSERT_TRUE(pipeline.begin());

    estimator.pose = Pose{0, 0, 90};
    const auto first = pipeline.tick(0).velocity; // nothing to compare with yet
    EXPECT_DOUBLE_EQ(first.forward, 0);

    estimator.pose = Pose{-1, 5, 90}; // facing +y: 5 in forward, 1 in left, in 0.5 s
    const auto v = pipeline.tick(500000).velocity;
    EXPECT_NEAR(v.forward, 10, 1e-9);
    EXPECT_NEAR(v.left, 2, 1e-9);
    EXPECT_NEAR(v.turn, 0, 1e-9);
}

TEST(Pipeline, VelocityTurnsTheShortWay) {
    PoseEstimator estimator;
    Config        c;
    c.estimator = &estimator;
    Pipeline pipeline(c);
    ASSERT_TRUE(pipeline.begin());
    estimator.pose = Pose{0, 0, 350};
    pipeline.tick(0);
    estimator.pose = Pose{0, 0, 10};
    EXPECT_NEAR(pipeline.tick(500000).velocity.turn, 40, 1e-9);
}

TEST(Pipeline, SetPoseIsNotSpeed) {
    PoseEstimator estimator;
    Config        c;
    c.estimator = &estimator;
    Pipeline pipeline(c);
    ASSERT_TRUE(pipeline.begin());
    pipeline.tick(0);
    pipeline.setPose(Pose{100, 100, 0});
    EXPECT_DOUBLE_EQ(pipeline.tick(10000).velocity.forward, 0);
    EXPECT_DOUBLE_EQ(pipeline.tick(20000).velocity.forward, 0); // still, after the jump
}

} // namespace
} // namespace locagatr
