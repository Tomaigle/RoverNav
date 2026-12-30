#pragma once

#include <mutex>
#include <optional>

#include "mavros_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rover_vehicle/timing.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "rover_interfaces/msg/vehicle_state.hpp"

namespace rover_vehicle
{
using MavState = mavros_msgs::msg::State;
using NavOdom = nav_msgs::msg::Odometry;
using BatState = sensor_msgs::msg::BatteryState;

struct Timeouts
{
  double state;
  double odom;
  double battery;
};

struct Snapshot
{
  MavState state;
  NavOdom odom;
  BatState battery;

  double state_age{-1.0};
  double odom_age{-1.0};
  double battery_age{-1.0};
  bool link_ok{false};
  bool odom_ok{false};
  bool battery_ok{false};

  bool armed() const {return link_ok and state.armed;}
  uint8_t blocker() const
  {
    using Msg = rover_interfaces::msg::VehicleState;
    if (!link_ok) {
      return Msg::NO_FC;
    }
    if (!state.armed) {
      return Msg::NOT_ARMED;
    }
    if (state.mode != "GUIDED") {
      return Msg::NOT_GUIDED;
    }
    if (!odom_ok) {
      return Msg::NO_ODOM;
    }
    return Msg::OK;
  }
};

class VehicleStateCache {
public:
  explicit VehicleStateCache(Timeouts timeouts);

  std::optional<MavState> update_state(const MavState & msg);
  void update_odom(const NavOdom & msg);
  void update_battery(const BatState & msg);

  Snapshot snapshot() const;

private:
  Timeouts timeouts_;

  mutable std::mutex mutex_;
  Stamped<MavState> state_;
  Stamped<NavOdom> odom_;
  Stamped<BatState> battery_;
};
} // namespace rover_vehicle
