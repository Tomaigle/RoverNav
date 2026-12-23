#pragma once

namespace rover_vehicle {
struct AckermanParams {
  double wheelbase;
  double max_steer;
  double max_speed;
  double max_reverse;
  double v_min;
};

struct VehicleCmd {
  double speed;
  double yaw_rate;
};

VehicleCmd limit_cmd(double v, double omega, const AckermanParams &p);

} // namespace rover_vehicle
