#pragma once
#include <utility>

namespace rover_vehicle
{
struct AckermannParams
{
  double wheelbase;
  double max_steer;
  double max_speed;
  double max_reverse;
  double v_min;
};

struct VehicleCmd
{
  double speed;
  double yaw_rate;
};

std::pair<VehicleCmd, bool> limit_cmd(double v, double omega, const AckermannParams & p);

} // namespace rover_vehicle
