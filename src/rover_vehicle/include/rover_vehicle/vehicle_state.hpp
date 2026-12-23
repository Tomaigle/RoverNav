#pragma once

#include <chrono>
#include <mutex>
#include <optional>

#include "mavros_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

namespace rover_vehicle {
using MavState = mavros_msgs::msg::State;
using NavOdom = nav_msgs::msg::Odometry;
using BatState = sensor_msgs::msg::BatteryState;
using SteadyTP = std::chrono::steady_clock::time_point;

template <typename T> struct Stamped {
  T msg{};
  SteadyTP time{};
  bool received{false};

  void set(const T &m) {
    msg = m;
    time = std::chrono::steady_clock::now();
    received = true;
  }
};

struct Timeouts {
  double state;
  double odom;
  double battery;
};

struct Snapshot {
  MavState state;
  NavOdom odom;
  BatState battery;

  double state_age{-1.0};
  double odom_age{-1.0};
  double battery_age{-1.0};
  bool link_ok{false};
  bool odom_ok{false};
  bool battery_ok{false};

  bool armed() const { return link_ok and state.armed; }
  bool ready() const { return armed() and odom_ok and battery_ok; }
};

class VehicleStateCache {
public:
  explicit VehicleStateCache(Timeouts timeouts);

  std::optional<MavState> update_state(const MavState &msg);
  void update_odom(const NavOdom &msg);
  void update_battery(const BatState &msg);

  Snapshot snapshot() const;

private:
  Timeouts timeouts_;

  mutable std::mutex mutex_;
  Stamped<MavState> state_;
  Stamped<NavOdom> odom_;
  Stamped<BatState> battery_;
};
} // namespace rover_vehicle
