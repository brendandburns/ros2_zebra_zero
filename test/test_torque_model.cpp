#include <cmath>
#include <limits>

#include "gtest/gtest.h"
#include "torque_model.h"

TEST(TorqueModel, ConvertsMotorTorqueAndCompensatesSignedSpeed)
{
  zebra_zero::TorqueModel model;
  int pwm = 0;
  bool limited = false;
  ASSERT_TRUE(model.to_pwm(0.0365, 0.0, pwm, limited));
  EXPECT_EQ(pwm, 31);
  EXPECT_FALSE(limited);
  ASSERT_TRUE(model.to_pwm(-0.0365, 0.0, pwm, limited));
  EXPECT_EQ(pwm, -31);

  const double counts_at_100_rad_per_second = 100.0 * 4000.0 / (2.0 * std::acos(-1.0));
  ASSERT_TRUE(model.to_pwm(0.0365, counts_at_100_rad_per_second, pwm, limited));
  EXPECT_EQ(pwm, 70);
  ASSERT_TRUE(model.to_pwm(0.0365, -counts_at_100_rad_per_second, pwm, limited));
  EXPECT_EQ(pwm, -7);
  ASSERT_TRUE(model.to_pwm(0.0, counts_at_100_rad_per_second, pwm, limited));
  EXPECT_EQ(pwm, 39);
}

TEST(TorqueModel, LimitsTorqueAndVoltageAndRejectsNonfiniteInput)
{
  zebra_zero::TorqueModel model;
  int pwm = 0;
  bool limited = false;
  ASSERT_TRUE(model.to_pwm(100.0, 0.0, pwm, limited));
  EXPECT_EQ(pwm, 37);
  EXPECT_TRUE(limited);
  ASSERT_TRUE(model.to_pwm(-100.0, 0.0, pwm, limited));
  EXPECT_EQ(pwm, -37);
  EXPECT_TRUE(limited);
  for (const double speed : {-1e8, 1e8}) {
    ASSERT_TRUE(model.to_pwm(0.0, speed, pwm, limited));
    EXPECT_EQ(pwm, speed < 0.0 ? -255 : 255);
    EXPECT_TRUE(limited);
  }
  for (const double invalid : {
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
  {
    EXPECT_FALSE(model.to_pwm(invalid, 0.0, pwm, limited));
    EXPECT_FALSE(model.to_pwm(0.0, invalid, pwm, limited));
  }
}

TEST(TorqueModel, UsesConfiguredElectricalAndEncoderParameters)
{
  zebra_zero::TorqueModel model;
  int pwm = 0;
  bool limited = false;
  model.resistance = 5.92;
  ASSERT_TRUE(model.to_pwm(0.0365, 0.0, pwm, limited));
  EXPECT_EQ(pwm, 63);
  model.resistance = 2.96;
  model.torque_constant = 0.073;
  ASSERT_TRUE(model.to_pwm(0.0365, 0.0, pwm, limited));
  EXPECT_EQ(pwm, 16);
  model.torque_constant = 0.0365;
  model.encoder_counts_per_revolution = 8000.0;
  const double counts = 100.0 * 4000.0 / (2.0 * std::acos(-1.0));
  ASSERT_TRUE(model.to_pwm(0.0365, counts, pwm, limited));
  EXPECT_EQ(pwm, 51);
  model.back_emf_constant = 0.073;
  ASSERT_TRUE(model.to_pwm(0.0365, counts, pwm, limited));
  EXPECT_EQ(pwm, 70);
  model.continuous_torque = 0.01;
  ASSERT_TRUE(model.to_pwm(0.0365, 0.0, pwm, limited));
  EXPECT_EQ(pwm, 9);
  EXPECT_TRUE(limited);
}
