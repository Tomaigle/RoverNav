#pragma once

namespace rover_vehicle
{
/**
 * @class AckermannParams
 * @brief [TODO: Wywalic struct to parametrow rosa, potencjalnie caly plik
 * useless jak nav2 ma clampa tylko NaN przepuszcz]
 *
 */
struct AckermannParams
{
  double wheelbase;
  double max_steer;
  double max_speed;
  double max_reverse; // zakladamy negatywne wartosci dla cofania
  double v_min;
};

struct VehicleCmd
{
  double speed;
  double yaw_rate;
};

VehicleCmd limit_cmd(double v, double omega, const AckermannParams & p);

} // namespace rover_vehicle
