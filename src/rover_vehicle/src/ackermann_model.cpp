#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "rover_vehicle/ackermann_model.hpp"

namespace rover_vehicle
{
std::pair<VehicleCmd, bool> limit_cmd(double v, double omega, const AckermannParams & p)
{
  VehicleCmd cmd{};

  if (!std::isfinite(v) or !std::isfinite(omega)) {
    return {cmd, true};
  }

  cmd.speed = std::clamp(v, p.max_reverse, p.max_speed);

  if (std::abs(cmd.speed) < p.v_min) {
    cmd.yaw_rate = 0.0;
  } else {
    const double w_max =
      std::abs(cmd.speed) * std::tan(p.max_steer) / p.wheelbase;
    cmd.yaw_rate = std::clamp(omega, -w_max, w_max);
  }

  return {cmd, cmd.speed != v or cmd.yaw_rate != omega};
}
} // namespace rover_vehicle
