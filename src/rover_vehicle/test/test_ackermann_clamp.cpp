#include <cmath>
#include <gtest/gtest.h>
#include <limits>

#include "rover_vehicle/ackermann_model.hpp"
#include "rover_vehicle/vehicle_state.hpp"

using rover_vehicle::AckermannParams;
using rover_vehicle::limit_cmd;

namespace
{
constexpr AckermannParams kParams{
  .wheelbase = 0.2255,
  .max_steer = 0.6,
  .max_speed = 1.0,
  .max_reverse = -0.5,
  .v_min = 0.05
};
}  // namespace

TEST(LimitCmd, NonFiniteReturnsZeroAndLimited) {
  for (const auto bad : {
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(),
  })
  {
    const auto [cmd, limited] = limit_cmd(bad, 0.2, kParams);

    EXPECT_DOUBLE_EQ(cmd.speed, 0.0);
    EXPECT_DOUBLE_EQ(cmd.yaw_rate, 0.0);
    EXPECT_TRUE(limited);
    EXPECT_TRUE(limit_cmd(0.5, bad, kParams).second);
  }
}

TEST(LimitCmd, ClampsSpeedAndReverse) {
  const auto [high, limited_high] = limit_cmd(5.0, 0.0, kParams);
  EXPECT_DOUBLE_EQ(high.speed, kParams.max_speed);
  EXPECT_DOUBLE_EQ(high.yaw_rate, 0.0);
  EXPECT_TRUE(limited_high);

  const auto [low, limited_low] = limit_cmd(-5.0, 0.0, kParams);
  EXPECT_DOUBLE_EQ(low.speed, kParams.max_reverse);
  EXPECT_DOUBLE_EQ(low.yaw_rate, 0.0);
  EXPECT_TRUE(limited_low);
}

TEST(LimitCmd, BelowVMinZerosYawRate) {
  const auto [cmd, limited] = limit_cmd(0.04, 0.8, kParams);
  EXPECT_DOUBLE_EQ(cmd.speed, 0.04);
  EXPECT_DOUBLE_EQ(cmd.yaw_rate, 0.0);
  EXPECT_TRUE(limited);
}

TEST(LimitCmd, ClampsYawRate) {
  const double v = 1.0;
  const double w_max = std::abs(v) * std::tan(kParams.max_steer) / kParams.wheelbase;

  const auto [ok, lim_ok] = limit_cmd(v, 0.5 * w_max, kParams);
  EXPECT_DOUBLE_EQ(ok.speed, v);
  EXPECT_NEAR(ok.yaw_rate, 0.5 * w_max, 1e-12);
  EXPECT_FALSE(lim_ok);

  const auto [clamped, lim_clamped] = limit_cmd(v, 10.0 * w_max, kParams);
  EXPECT_DOUBLE_EQ(clamped.speed, v);
  EXPECT_NEAR(clamped.yaw_rate, w_max, 1e-12);
  EXPECT_TRUE(lim_clamped);

  const double v_rev = -1.0;
  const double w_max_rev =
    std::abs(kParams.max_reverse) * std::tan(kParams.max_steer) / kParams.wheelbase;
  const auto [neg_clamped, lim_neg] = limit_cmd(v_rev, -10.0 * w_max_rev, kParams);
  EXPECT_DOUBLE_EQ(neg_clamped.speed, kParams.max_reverse);
  EXPECT_NEAR(neg_clamped.yaw_rate, -w_max_rev, 1e-12);
  EXPECT_TRUE(lim_neg);
}

TEST(Blocker, Priority) {
  using Msg = rover_interfaces::msg::VehicleState;
  rover_vehicle::Snapshot s;

  EXPECT_EQ(s.blocker(), Msg::NO_FC);
  s.link_ok = true;
  EXPECT_EQ(s.blocker(), Msg::NOT_ARMED);
  s.state.armed = true;
  EXPECT_EQ(s.blocker(), Msg::NOT_GUIDED);
  s.state.mode = "GUIDED";
  EXPECT_EQ(s.blocker(), Msg::NO_ODOM);
  s.odom_ok = true;
  EXPECT_EQ(s.blocker(), Msg::OK);
}
