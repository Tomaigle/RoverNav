#include "rover_odom/odom_filter.hpp"
#include <cmath>
#include <initializer_list>


namespace
{
bool all_finite(const rover_odom::Sample & s)
{ // I hate this but have no better idea how to do it so blasphemy it is
  for (const auto & field : {s.stamp_s, s.x, s.y, s.z, s.qx, s.qy, s.qz, s.qw, s.vx, s.vy, s.vz,
      s.wx,
      s.wy, s.wz})
  {
    if (!std::isfinite(field)) {
      return false;
    }
  }
  return true;
}

bool is_bad_quat(const rover_odom::Sample & s, double tol)
{
  const double norm = std::hypot(std::hypot(s.qx, s.qy, s.qz), s.qw);
  return std::abs(norm - 1.0) > tol;
}
using rover_odom::Sample;

Sample flatten(const Sample & s)
{
  const double yaw = std::atan2(2.0 * (s.qw * s.qz + s.qx * s.qy),
      1.0 - 2.0 * (s.qy * s.qy + s.qz * s.qz));

  Sample out{s};
  out.z = 0.0;
  out.qx = 0.0;
  out.qy = 0.0;
  out.vz = 0.0;
  out.wx = 0.0;
  out.wy = 0.0;
  out.qz = std::sin(yaw / 2.0);
  out.qw = std::cos(yaw / 2.0);
  return out;
}
}

namespace rover_odom
{
OdomFilter::OdomFilter(const Config & config)
: config_(config) {}


Result OdomFilter::update(const Sample & in, double now_s)
{

  if (!all_finite(in) or !std::isfinite(now_s)) {
    return Result{Reject::NotFinite, in};
  }
  if (is_bad_quat(in, config_.quat_tol)) {
    return Result{Reject::BadQuat, in};
  }
  if (last_stamp_s_ and in.stamp_s <=
    last_stamp_s_.value() and last_stamp_s_.value() - in.stamp_s <=
    config_.restart_gap_s)                                                                                                                                                                                     // TODO: make this 1.0 take the ros2 param
  {
    return Result{Reject::OldStamp, in};
  }
  if (config_.max_age_s > 0 and (now_s - in.stamp_s) > config_.max_age_s) {
    return Result{Reject::TooOld, in};
  }
  last_stamp_s_ = in.stamp_s;
  return Result{Reject::None, flatten(in)};
}
}
