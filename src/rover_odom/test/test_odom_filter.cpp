#include <cmath>
#include <gtest/gtest.h>

#include "rover_odom/odom_filter.hpp"

namespace rover_odom
{

double deg_to_rad(double deg)
{
  return deg * M_PI / 180.0;
}

void expect_sample_near(const Sample & a, const Sample & b, double tol = 1e-9)
{
  EXPECT_NEAR(a.stamp_s, b.stamp_s, tol);
  EXPECT_NEAR(a.x, b.x, tol);
  EXPECT_NEAR(a.y, b.y, tol);
  EXPECT_NEAR(a.z, b.z, tol);
  EXPECT_NEAR(a.qx, b.qx, tol);
  EXPECT_NEAR(a.qy, b.qy, tol);
  EXPECT_NEAR(a.qz, b.qz, tol);
  EXPECT_NEAR(a.qw, b.qw, tol);
  EXPECT_NEAR(a.vx, b.vx, tol);
  EXPECT_NEAR(a.vy, b.vy, tol);
  EXPECT_NEAR(a.vz, b.vz, tol);
  EXPECT_NEAR(a.wx, b.wx, tol);
  EXPECT_NEAR(a.wy, b.wy, tol);
  EXPECT_NEAR(a.wz, b.wz, tol);
}

TEST(OdomFilter, RejectsBadQuat)
{
  OdomFilter filter{Config{}};
  Sample s{};
  s.qw = 0.0;
  EXPECT_EQ(filter.update(s, 10.0).reject, Reject::BadQuat);
}

TEST(OdomFilter, RejectsDuplicateStamp)
{
  OdomFilter filter{Config{}};
  Sample s{};
  s.stamp_s = 10.0;
  EXPECT_TRUE(filter.update(s, 10.0).ok());
  EXPECT_EQ(filter.update(s, 10.0).reject, Reject::OldStamp);
}

TEST(OdomFilter, YawIsUnchanged)
{
  OdomFilter filter{Config{}};
  Sample s{};
  s.stamp_s = 10.0;
  s.qz = std::sin(deg_to_rad(45.0));
  s.qw = std::cos(deg_to_rad(45.0));
  const Result r = filter.update(s, 10.0);
  ASSERT_TRUE(r.ok());
  expect_sample_near(r.sample, s);
}

TEST(OdomFilter, RollIsRemoved)
{
  OdomFilter filter{Config{}};
  Sample s{};
  s.stamp_s = 10.0;
  s.qx = std::sin(deg_to_rad(5.0));
  s.qw = std::cos(deg_to_rad(5.0));
  const Result r = filter.update(s, 10.0);
  ASSERT_TRUE(r.ok());

  Sample expected = s;
  expected.qx = 0.0;
  expected.qw = 1.0;
  expect_sample_near(r.sample, expected);
}

TEST(OdomFilter, PitchIsRemoved)
{
  OdomFilter filter{Config{}};
  Sample s{};
  s.stamp_s = 10.0;
  s.qy = std::sin(deg_to_rad(5.0));
  s.qw = std::cos(deg_to_rad(5.0));
  const Result r = filter.update(s, 10.0);
  ASSERT_TRUE(r.ok());

  Sample expected = s;
  expected.qy = 0.0;
  expected.qw = 1.0;
  expect_sample_near(r.sample, expected);
}

TEST(OdomFilter, YawSurvivesPitch)
{
  OdomFilter filter{Config{}};
  Sample s{};
  s.stamp_s = 10.0;
  const double cy = std::cos(deg_to_rad(45.0)), sy = std::sin(deg_to_rad(45.0));
  const double cp = std::cos(deg_to_rad(5.0)), sp = std::sin(deg_to_rad(5.0));
  s.qw = cy * cp;
  s.qx = -sy * sp;
  s.qy = cy * sp;
  s.qz = sy * cp;
  const Result r = filter.update(s, 10.0);
  ASSERT_TRUE(r.ok());

  Sample expected = s;
  expected.qx = 0.0;
  expected.qy = 0.0;
  expected.qz = sy;
  expected.qw = cy;
  expect_sample_near(r.sample, expected);
}

TEST(OdomFilter, VerticalAndTiltRatesAreZero)
{
  OdomFilter filter{Config{}};
  Sample s{};
  s.stamp_s = 10.0;
  s.x = 1.0;
  s.y = 2.0;
  s.z = 3.0;
  s.vx = 4.0;
  s.vy = 5.0;
  s.vz = 6.0;
  s.wx = 7.0;
  s.wy = 8.0;
  s.wz = 9.0;

  const Result r = filter.update(s, 10.0);
  ASSERT_TRUE(r.ok());

  Sample expected = s;
  expected.z = expected.vz = expected.wx = expected.wy = 0.0;
  expect_sample_near(r.sample, expected);
}

TEST(OdomFilter, TiltedBadQuatIsRejected)
{
  OdomFilter filter{Config{}};
  Sample s{};
  s.qx = 0.5;
  EXPECT_EQ(filter.update(s, 10.0).reject, Reject::BadQuat);
}

}  // namespace rover_odom
