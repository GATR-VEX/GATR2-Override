// processors_gtest.cpp
// Each processor alone: raw readings in, inches and degrees out.

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "locagatr/processors/drive_motor_processor.h"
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

// --- Drive motors ---

// 4 in wheels, direct drive: 4 pi in per 360 motor degrees.
constexpr double kDegreesPerInch = 360.0 / (4.0 * kPi);

// The mecanum drive on the GATR2 Override robot: two motors per corner, some reversed.
DriveMotors mecanum() {
    DriveMotors d;
    d.front_left     = {-1, 2};
    d.front_right    = {5, -6};
    d.back_left      = {3, -4};
    d.back_right     = {-7, 8};
    d.wheel_diameter = 4.0;
    d.mecanum        = true;
    return d;
}

// Wheel travel per corner, in, into motor degrees as the encoders report them.
SensorMap drive(double fl, double fr, double bl, double br) {
    SensorMap  s;
    const auto put = [&](int8_t port, double inches) {
        const double degrees              = inches * kDegreesPerInch;
        s.motor_positions[std::abs(port)] = port < 0 ? -degrees : degrees;
    };
    put(-1, fl), put(2, fl), put(5, fr), put(-6, fr);
    put(3, bl), put(-4, bl), put(-7, br), put(8, br);
    return s;
}

TEST(DriveMotorProcessor, Forward) {
    DriveMotorProcessor p({.drive = mecanum()});
    ASSERT_TRUE(p.begin());
    MotionMap m;
    p.process(drive(12, 12, 12, 12), m);
    EXPECT_NEAR(*m.find("drive")->forward, 12, 1e-9);
    EXPECT_NEAR(*m.find("drive")->lateral, 0, 1e-9);
}

TEST(DriveMotorProcessor, MecanumStrafeLeft) {
    DriveMotorProcessor p({.drive = mecanum()});
    ASSERT_TRUE(p.begin());
    MotionMap m;
    p.process(drive(-5, 5, 5, -5), m);
    EXPECT_NEAR(*m.find("drive")->forward, 0, 1e-9);
    EXPECT_NEAR(*m.find("drive")->lateral, 5, 1e-9);
}

TEST(DriveMotorProcessor, TurnInPlaceCancels) {
    DriveMotorProcessor p({.drive = mecanum()});
    ASSERT_TRUE(p.begin());
    MotionMap m;
    p.process(drive(-8, 8, -8, 8), m);
    EXPECT_NEAR(*m.find("drive")->forward, 0, 1e-9);
    EXPECT_NEAR(*m.find("drive")->lateral, 0, 1e-9);
}

TEST(DriveMotorProcessor, TankWithGearRatio) {
    DriveMotors tank;
    tank.front_left     = {1, 2};
    tank.front_right    = {-3, -4};
    tank.gear_ratio     = 0.5; // wheel turns per motor turn
    tank.wheel_diameter = 4.0;
    DriveMotorProcessor p({.drive = tank});
    ASSERT_TRUE(p.begin());
    SensorMap s;
    s.motor_positions[1] = s.motor_positions[2] = 360;
    s.motor_positions[3] = s.motor_positions[4] = -360; // reversed motors
    MotionMap m;
    p.process(s, m);
    EXPECT_NEAR(*m.find("drive")->forward, 0.5 * 4.0 * kPi, 1e-9);
    EXPECT_FALSE(m.find("drive")->lateral.has_value());
}

TEST(DriveMotorProcessor, MissingMotorGivesNothing) {
    DriveMotorProcessor p({.drive = mecanum()});
    ASSERT_TRUE(p.begin());
    SensorMap s = drive(1, 1, 1, 1);
    s.motor_positions[8].reset();
    MotionMap m;
    p.process(s, m);
    EXPECT_EQ(m.find("drive"), nullptr);
}

TEST(DriveMotorProcessor, NeedsBothSidesAllMecanumCornersAndAWheel) {
    DriveMotors one_side;
    one_side.front_left     = {1};
    one_side.wheel_diameter = 4.0;
    DriveMotorProcessor p_one_side({.drive = one_side});
    EXPECT_FALSE(p_one_side.begin());

    DriveMotors missing_corner = mecanum();
    missing_corner.back_right.clear();
    DriveMotorProcessor p_missing_corner({.drive = missing_corner});
    EXPECT_FALSE(p_missing_corner.begin());

    DriveMotors no_wheel    = mecanum();
    no_wheel.wheel_diameter = 0;
    DriveMotorProcessor p_no_wheel({.drive = no_wheel});
    EXPECT_FALSE(p_no_wheel.begin());
}

} // namespace
} // namespace locagatr
