// odometry_estimator_gtest.cpp
// Measurements in, pose out. The robot below writes the totals a set of
// processors would: left and right forward wheels 3 in either side of
// center, a sideways wheel 2 in ahead, the IMU's yaw.

#include "locagatr/estimators/odometry_estimator.h"

#include <gtest/gtest.h>

#include <cmath>

namespace locagatr
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

struct Robot {
    double left = 0, right = 0, back = 0; // in rolled
    double yaw        = 0;                 // deg
    double wheel_yaw  = 100;               // deg, its own baseline
    bool   imu        = true;
    bool   has_back   = true;
    bool   wheel_pair = false;

    MotionMap motion() const {
        MotionMap m;
        Measurement* l = m.add("left");
        l->forward     = left;
        l->offset      = 3.0;
        Measurement* r = m.add("right");
        r->forward     = right;
        r->offset      = -3.0;
        if (has_back) {
            Measurement* b = m.add("back");
            b->lateral     = back;
            b->offset      = 2.0;
        }
        if (imu) {
            Measurement* i = m.add("VEX_IMU");
            i->yaw         = yaw;
            i->pitch       = 1.5;
            i->roll        = -0.5;
        }
        if (wheel_pair) {
            m.add("wheel pair")->yaw = wheel_yaw;
        }
        return m;
    }

    // Robot frame motion with the turn, as the wheels see it.
    void move(double forward, double lateral, double turn_deg) {
        const double turn = turn_deg * kPi / 180.0;
        left += forward - 3.0 * turn;
        right += forward + 3.0 * turn;
        back += lateral + 2.0 * turn;
        yaw += turn_deg;
        wheel_yaw += turn_deg;
    }
};

using Weighted       = OdometryEstimator::Weighted;
using WeightedInputs = OdometryEstimator::WeightedInputs;

OdometryEstimator::Config chosen(WeightedInputs forward) {
    return {
        .forward = std::move(forward),
        .lateral = {"back"},
        .heading = {"VEX_IMU"},
        .pitch   = {"VEX_IMU"},
        .roll    = {"VEX_IMU"},
    };
}

struct Started {
    OdometryEstimator estimator;
    explicit Started(WeightedInputs forward = {"left"})
        : estimator(chosen(std::move(forward))) {
        EXPECT_TRUE(estimator.begin());
    }
    explicit Started(const OdometryEstimator::Config& config) : estimator(config) {
        EXPECT_TRUE(estimator.begin());
    }
};

TEST(OdometryEstimator, NeedsSomethingChosen) {
    OdometryEstimator e(OdometryEstimator::Config{});
    EXPECT_FALSE(e.begin());
}

TEST(OdometryEstimator, WeightsAreAllGivenAboveZeroAndSumToOne) {
    OdometryEstimator thirds(chosen({{"left", 0.1}, {"right", 0.2}, {"back", 0.7}}));
    EXPECT_TRUE(thirds.begin()); // 0.1 + 0.2 + 0.7 is not exactly 1 in doubles
    OdometryEstimator ones(chosen({{"left", 1}, {"right", 1}}));
    EXPECT_FALSE(ones.begin());
    OdometryEstimator mixed(chosen({{"left", 0.5}, {"right"}}));
    EXPECT_FALSE(mixed.begin());
    OdometryEstimator zero(chosen({{"left", 1}, {"right", 0}}));
    EXPECT_FALSE(zero.begin());
    OdometryEstimator negative(chosen({{"left", 1.5}, {"right", -0.5}}));
    EXPECT_FALSE(negative.begin());
    OdometryEstimator not_a_number(chosen({{"left", std::nan("")}}));
    EXPECT_FALSE(not_a_number.begin());
}

TEST(OdometryEstimator, FirstTickSetsBaselinesWithoutMoving) {
    Started s;
    Robot   robot;
    robot.left        = 500;
    robot.yaw         = 37;
    const Estimate e  = s.estimator.update(robot.motion(), SensorMap{});
    EXPECT_TRUE(e.tracking);
    EXPECT_DOUBLE_EQ(e.pose.x, 0);
    EXPECT_DOUBLE_EQ(e.pose.heading, 0); // the first yaw keeps the set heading
    EXPECT_DOUBLE_EQ(e.pose.pitch, 1.5);
    EXPECT_DOUBLE_EQ(e.pose.roll, -0.5);
}

TEST(OdometryEstimator, DrivesStraight) {
    Started s;
    Robot   robot;
    s.estimator.update(robot.motion(), SensorMap{});
    robot.move(10, 0, 0);
    const Estimate e = s.estimator.update(robot.motion(), SensorMap{});
    EXPECT_NEAR(e.pose.x, 10, 1e-9);
    EXPECT_NEAR(e.motion.forward, 10, 1e-9);
}

TEST(OdometryEstimator, TurnInPlaceStaysPut) {
    Started s;
    Robot   robot;
    s.estimator.update(robot.motion(), SensorMap{});
    for (int i = 0; i < 9; ++i) {
        robot.move(0, 0, 10);
        s.estimator.update(robot.motion(), SensorMap{});
    }
    const Pose p = s.estimator.update(robot.motion(), SensorMap{}).pose;
    EXPECT_NEAR(p.x, 0, 1e-9);
    EXPECT_NEAR(p.y, 0, 1e-9);
    EXPECT_NEAR(p.heading, 90, 1e-9);
}

TEST(OdometryEstimator, TwoForwardWheelsAveraged) {
    Started s({"left", "right"});
    Robot   robot;
    s.estimator.update(robot.motion(), SensorMap{});
    robot.left += 4;
    robot.right += 2;
    EXPECT_NEAR(s.estimator.update(robot.motion(), SensorMap{}).pose.x, 3, 1e-9);
}

TEST(OdometryEstimator, WeightedForward) {
    Started s({{"left", 0.75}, {"right", 0.25}});
    Robot   robot;
    s.estimator.update(robot.motion(), SensorMap{});
    robot.left += 4;
    robot.right += 2;
    // 0.75 * 4 + 0.25 * 2
    EXPECT_NEAR(s.estimator.update(robot.motion(), SensorMap{}).pose.x, 3.5, 1e-9);
}

TEST(OdometryEstimator, HeadingFallsBackWithoutAJump) {
    OdometryEstimator::Config c = chosen({"left"});
    c.heading                   = {"VEX_IMU", "wheel pair"};
    Started s(c);
    Robot   robot;
    robot.wheel_pair = true;
    s.estimator.update(robot.motion(), SensorMap{});
    robot.move(0, 0, 30);
    EXPECT_NEAR(s.estimator.update(robot.motion(), SensorMap{}).pose.heading, 30, 1e-9);

    robot.imu = false; // the wheel pair's total is 100 deg off; the heading carries on
    Estimate e = s.estimator.update(robot.motion(), SensorMap{});
    EXPECT_NEAR(e.pose.heading, 30, 1e-9);
    EXPECT_EQ(e.missing, nullptr);
    robot.move(0, 0, 15);
    EXPECT_NEAR(s.estimator.update(robot.motion(), SensorMap{}).pose.heading, 45, 1e-9);

    robot.imu = true; // back to the IMU, still no jump
    robot.move(0, 0, 5);
    EXPECT_NEAR(s.estimator.update(robot.motion(), SensorMap{}).pose.heading, 50, 1e-9);
}

TEST(OdometryEstimator, PitchAndRollFromTheirOwnSources) {
    OdometryEstimator::Config c = chosen({"left"});
    c.pitch                     = {"tilt", "VEX_IMU"};
    c.roll                      = {"tilt"};
    Started   s(c);
    Robot     robot;
    MotionMap m          = robot.motion();
    m.add("tilt")->pitch = 4.0; // no roll from it
    const Pose p         = s.estimator.update(m, SensorMap{}).pose;
    EXPECT_DOUBLE_EQ(p.pitch, 4.0);
    EXPECT_DOUBLE_EQ(p.roll, 0); // never read: holds
}

TEST(OdometryEstimator, QuarterCircleEndsWhereTheArcDoes) {
    Started      s;
    Robot        robot;
    const double radius = 24;
    s.estimator.update(robot.motion(), SensorMap{});
    for (int i = 0; i < 30; ++i) {
        robot.move(radius * 3.0 * kPi / 180.0, 0, 3.0);
        s.estimator.update(robot.motion(), SensorMap{});
    }
    const Pose p = s.estimator.update(robot.motion(), SensorMap{}).pose;
    EXPECT_NEAR(p.x, radius, 1e-9);
    EXPECT_NEAR(p.y, radius, 1e-9);
    EXPECT_NEAR(p.heading, 90, 1e-9);
}

TEST(OdometryEstimator, StrafesLeftWhileFacingUp) {
    Started s;
    Robot   robot;
    s.estimator.update(robot.motion(), SensorMap{});
    robot.move(0, 0, 90);
    s.estimator.update(robot.motion(), SensorMap{});
    robot.move(0, 10, 0);
    const Pose p = s.estimator.update(robot.motion(), SensorMap{}).pose;
    EXPECT_NEAR(p.x, -10, 1e-9); // facing +y, left is -x
    EXPECT_NEAR(p.y, 0, 1e-9);
}

TEST(OdometryEstimator, MissingMeasurementWaitsThenTakesTheWholeDifference) {
    Started s;
    Robot   robot;
    s.estimator.update(robot.motion(), SensorMap{});
    robot.has_back = false;
    robot.move(5, 0, 20);
    const Estimate waiting = s.estimator.update(robot.motion(), SensorMap{});
    EXPECT_FALSE(waiting.tracking);
    EXPECT_STREQ(waiting.missing, "back"); // says which one
    EXPECT_DOUBLE_EQ(waiting.pose.x, 0);
    EXPECT_NEAR(waiting.pose.heading, 20, 1e-9); // heading still follows the IMU
    robot.has_back = true;
    robot.move(5, 0, 0);
    const Pose p = s.estimator.update(robot.motion(), SensorMap{}).pose;
    // 5 in along a 20 deg arc, then 5 in straight at 20 deg, all in one step:
    // the arc step treats it as one 10 in arc of 20 deg.
    EXPECT_NEAR(std::hypot(p.x, p.y), 10 * std::sin(kPi / 18) / (kPi / 18), 1e-9);
}

TEST(OdometryEstimator, SetPoseContinuesFromThere) {
    Started s;
    Robot   robot;
    robot.yaw = 37;
    s.estimator.update(robot.motion(), SensorMap{});
    Pose start;
    start.x       = 12;
    start.y       = 30;
    start.heading = 180;
    s.estimator.setPose(start);
    robot.move(6, 0, 0);
    const Pose p = s.estimator.update(robot.motion(), SensorMap{}).pose;
    EXPECT_NEAR(p.x, 6, 1e-9);
    EXPECT_NEAR(p.y, 30, 1e-9);
    EXPECT_NEAR(p.heading, 180, 1e-9);
    robot.move(0, 0, -270);
    EXPECT_NEAR(s.estimator.update(robot.motion(), SensorMap{}).pose.heading, 270, 1e-9);
}

TEST(OdometryEstimator, HeadingHoldsWithoutTheYawMeasurement) {
    Started s;
    Robot   robot;
    s.estimator.update(robot.motion(), SensorMap{});
    robot.move(0, 0, 45);
    s.estimator.update(robot.motion(), SensorMap{});
    robot.imu = false;
    robot.move(10, 0, 0);
    const Estimate e = s.estimator.update(robot.motion(), SensorMap{});
    const Pose     p = e.pose;
    EXPECT_STREQ(e.missing, "VEX_IMU");
    EXPECT_NEAR(p.heading, 45, 1e-9);
    EXPECT_NEAR(p.x, 10 * std::cos(kPi / 4), 1e-9);
}

TEST(Advance, FollowsTheArc) {
    Pose start;
    start.heading = 350;
    BodyMotion quarter;
    quarter.forward = 10.0 * kPi / 2.0; // radius 10
    quarter.turn    = 90;
    const Pose p    = advance(start, quarter);
    EXPECT_NEAR(p.heading, 80, 1e-9);
    // From heading 350, a left quarter circle of radius 10: 10 forward, 10 left.
    const double h = -10.0 * kPi / 180.0;
    EXPECT_NEAR(p.x, 10 * std::cos(h) - 10 * std::sin(h), 1e-9);
    EXPECT_NEAR(p.y, 10 * std::sin(h) + 10 * std::cos(h), 1e-9);
}

TEST(Advance, StraightKeepsHeading) {
    Pose start;
    start.heading = 90;
    BodyMotion straight;
    straight.forward = 5;
    straight.left    = 2;
    const Pose p     = advance(start, straight);
    EXPECT_NEAR(p.x, -2, 1e-9);
    EXPECT_NEAR(p.y, 5, 1e-9);
    EXPECT_NEAR(p.heading, 90, 1e-9);
}

} // namespace
} // namespace locagatr
