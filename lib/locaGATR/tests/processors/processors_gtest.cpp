// processors_gtest.cpp
// Each processor alone: raw readings in, inches and degrees out.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "locagatr/processors/imu_processor.h"
#include "locagatr/processors/tracking_wheel_processor.h"
#include "locagatr/processors/wheel_pair_processor.h"

namespace locagatr
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

// 2 in wheels, 4000 counts per turn.
constexpr double kInchesPerCount = 2.0 * kPi / 4000.0;

TrackingWheel wheel(const char* name, uint8_t port, Axis axis, double offset) {
    TrackingWheel w;
    w.name           = name;
    w.port           = port;
    w.axis           = axis;
    w.counts_per_rev = 4000;
    w.diameter       = 2.0;
    w.offset         = offset;
    return w;
}

TrackingWheel left() { return wheel("left", 0, Axis::kForward, 3.0); }
TrackingWheel right() { return wheel("right", 2, Axis::kForward, -3.0); }
TrackingWheel back() { return wheel("back", 1, Axis::kSideways, -2.0); }

std::vector<TrackingWheel> wheels() { return {left(), right(), back()}; }

// --- Tracking wheels ---

TEST(TrackingWheelProcessor, CountsToInchesByAxis) {
    TrackingWheelProcessor p({.wheels = wheels()});
    ASSERT_TRUE(p.begin());
    SensorMap s;
    s.encoder_counts[0] = 4000;
    s.encoder_counts[1] = -2000;
    MotionMap m;
    p.process(s, m);
    ASSERT_EQ(m.count, 2u); // right has no count
    EXPECT_NEAR(*m.find("left")->forward, 2 * kPi, 1e-9);
    EXPECT_DOUBLE_EQ(m.find("left")->offset, 3.0);
    EXPECT_FALSE(m.find("back")->forward.has_value());
    EXPECT_NEAR(*m.find("back")->lateral, -kPi, 1e-9);
    EXPECT_EQ(m.find("right"), nullptr);
}

TEST(TrackingWheelProcessor, ReversedWheel) {
    TrackingWheel reversed = left();
    reversed.direction     = -1;
    TrackingWheelProcessor p({.wheels = {reversed}});
    ASSERT_TRUE(p.begin());
    SensorMap s;
    s.encoder_counts[0] = 4000;
    MotionMap m;
    p.process(s, m);
    EXPECT_NEAR(*m.find("left")->forward, -2 * kPi, 1e-9);
}

TEST(TrackingWheelProcessor, TotalCarriesOnAcrossABoardRestart) {
    TrackingWheelProcessor p({.wheels = wheels()});
    ASSERT_TRUE(p.begin());
    SensorMap s;
    s.encoder_counts[0] = 1000;
    MotionMap m1;
    p.process(s, m1);

    s.encoder_counts[0] = 0; // the board restarted
    s.board.restarted   = true;
    MotionMap m2;
    p.process(s, m2);
    EXPECT_NEAR(*m2.find("left")->forward, 1000 * kInchesPerCount, 1e-9);

    s.encoder_counts[0] = 500;
    s.board.restarted   = false;
    MotionMap m3;
    p.process(s, m3);
    EXPECT_NEAR(*m3.find("left")->forward, 1500 * kInchesPerCount, 1e-9);
}

TEST(TrackingWheelProcessor, NeedsNamedMeasuredWheelsOnBoardPorts) {
    TrackingWheelProcessor none(TrackingWheelProcessor::Config{});
    EXPECT_FALSE(none.begin());

    std::vector<TrackingWheel> unnamed = wheels();
    unnamed[1].name                    = "";
    TrackingWheelProcessor p_unnamed({.wheels = unnamed});
    EXPECT_FALSE(p_unnamed.begin());

    std::vector<TrackingWheel> no_diameter = wheels();
    no_diameter[0].diameter                = 0;
    TrackingWheelProcessor p_no_diameter({.wheels = no_diameter});
    EXPECT_FALSE(p_no_diameter.begin());
}

// --- Wheel pair ---

TEST(WheelPairProcessor, YawFromTheDifference) {
    TrackingWheelProcessor wheels_p({.wheels = wheels()});
    WheelPairProcessor     pair({.left = left(), .right = right()});
    ASSERT_TRUE(wheels_p.begin());
    ASSERT_TRUE(pair.begin());

    // 90 deg counterclockwise in place: left (3 in left) rolls back 3 * pi/2,
    // right forward as much.
    const double arc = 3.0 * kPi / 2.0;
    SensorMap    s;
    s.encoder_counts[0] = static_cast<int32_t>(std::lround(-arc / kInchesPerCount));
    s.encoder_counts[2] = static_cast<int32_t>(std::lround(arc / kInchesPerCount));
    MotionMap m;
    wheels_p.process(s, m);
    pair.process(s, m);
    ASSERT_NE(m.find("wheel pair"), nullptr);
    EXPECT_NEAR(*m.find("wheel pair")->yaw, 90, 0.02);
}

TEST(WheelPairProcessor, NothingWithoutBothWheels) {
    WheelPairProcessor pair({.left = left(), .right = right()});
    ASSERT_TRUE(pair.begin());
    MotionMap m;
    m.add("left")->forward = 1.0;
    pair.process(SensorMap{}, m);
    EXPECT_EQ(m.find("wheel pair"), nullptr);
}

TEST(WheelPairProcessor, NeedsTwoForwardWheelsApart) {
    WheelPairProcessor sideways({.left = left(), .right = back()});
    EXPECT_FALSE(sideways.begin());
    WheelPairProcessor unnamed({.left = left(), .right = TrackingWheel{}});
    EXPECT_FALSE(unnamed.begin());
    WheelPairProcessor same_offset({.left = left(), .right = left()});
    EXPECT_FALSE(same_offset.begin());
}

// --- IMU ---

TEST(ImuProcessor, PassesYawPitchRollUnderItsName) {
    ImuProcessor p({.name = "VEX_IMU"});
    ASSERT_TRUE(p.begin());
    SensorMap s;
    MotionMap none;
    p.process(s, none);
    EXPECT_EQ(none.count, 0u);

    ImuSample imu;
    imu.rotation = 370;
    imu.pitch    = 2;
    imu.roll     = -1;
    s.imu        = imu;
    MotionMap m;
    p.process(s, m);
    EXPECT_DOUBLE_EQ(*m.find("VEX_IMU")->yaw, 370);
    EXPECT_DOUBLE_EQ(*m.find("VEX_IMU")->pitch, 2);
    EXPECT_DOUBLE_EQ(*m.find("VEX_IMU")->roll, -1);
}

TEST(ImuProcessor, NeedsAName) {
    ImuProcessor p(ImuProcessor::Config{});
    EXPECT_FALSE(p.begin());
}

} // namespace
} // namespace locagatr
