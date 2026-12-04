#include <gtest/gtest.h>

#include <array>
#include <string>

#include "arm_hardware/servo_protocol.hpp"

using arm_hardware::ServoCalibration;

TEST(ServoProtocol, JointZeroIsServoCenterPlusOffset)
{
  EXPECT_DOUBLE_EQ(arm_hardware::joint_to_servo_deg({1.0, 0.0}, 0.0), 90.0);
  EXPECT_NEAR(arm_hardware::joint_to_servo_deg({-1.0, -82.7}, 0.0), 7.3, 1e-9);
}

TEST(ServoProtocol, DirectionFlipsRotation)
{
  const double q = 30.0 * arm_hardware::kPi / 180.0;
  EXPECT_NEAR(arm_hardware::joint_to_servo_deg({1.0, 0.0}, q), 120.0, 1e-9);
  EXPECT_NEAR(arm_hardware::joint_to_servo_deg({-1.0, 0.0}, q), 60.0, 1e-9);
}

TEST(ServoProtocol, ConversionRoundTrip)
{
  for (const ServoCalibration cal : {ServoCalibration{1.0, 0.0}, ServoCalibration{-1.0, -82.7},
      ServoCalibration{-1.0, -61.8}})
  {
    for (double q = -1.5; q <= 1.5; q += 0.25) {
      EXPECT_NEAR(
        arm_hardware::servo_deg_to_joint(cal, arm_hardware::joint_to_servo_deg(cal, q)), q, 1e-12);
    }
  }
}

TEST(ServoProtocol, FormatCommand)
{
  EXPECT_EQ(arm_hardware::format_command({90.0, 7.34, 28.25, 123.456}), "a90.0b7.3c28.2d123.5e");
}

TEST(ServoProtocol, FormatCommandClampsToServoRange)
{
  EXPECT_EQ(arm_hardware::format_command({-5.0, 200.0, 0.0, 180.0}), "a0.0b180.0c0.0d180.0e");
}

TEST(ServoProtocol, ParseState)
{
  std::array<double, 4> v{};
  ASSERT_TRUE(arm_hardware::parse_state("s90.0,7.3,28.2,123.5", v));
  EXPECT_DOUBLE_EQ(v[0], 90.0);
  EXPECT_DOUBLE_EQ(v[1], 7.3);
  EXPECT_DOUBLE_EQ(v[2], 28.2);
  EXPECT_DOUBLE_EQ(v[3], 123.5);
  EXPECT_TRUE(arm_hardware::parse_state("s90.0,90.0,90.0,90.0\r", v));
}

TEST(ServoProtocol, ParseStateRejectsOtherLines)
{
  std::array<double, 4> v{1.0, 2.0, 3.0, 4.0};
  for (const std::string line : {"", "s", "Robot Arm Ready. cmd: a90b90c90d90e", "s90.0,90.0,90.0",
      "s90.0,90.0,90.0,90.0,90.0", "s90.0;90.0;90.0;90.0", "s90.0,abc,90.0,90.0",
      "s90.0,90.0,90.0,999.0", "s90.0,90.0,90.0,90.0xyz", "x90.0,90.0,90.0,90.0"})
  {
    EXPECT_FALSE(arm_hardware::parse_state(line, v)) << line;
  }
  EXPECT_DOUBLE_EQ(v[0], 1.0);      // 실패하면 출력은 건드리지 않는다
}
