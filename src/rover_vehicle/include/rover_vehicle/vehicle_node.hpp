#pragma once

#include "rclcpp/rclcpp.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include <chrono>
#include <mutex>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>

#include "mavros_msgs/msg/state.hpp"
#include "rover_interfaces/msg/vehicle_state.hpp"

namespace rover_vehicle {

class VehicleNode : public rclcpp::Node {
public:
  explicit VehicleNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  using VehicleState = rover_interfaces::msg::VehicleState;
  using MavState = mavros_msgs::msg::State;
  using NavOdom = nav_msgs::msg::Odometry;
  using BatState = sensor_msgs::msg::BatteryState;
  using SteadyTP = std::chrono::steady_clock::time_point;

  double state_publish_rate_hz_;
  double odom_timeout_;
  double state_timeout_;
  double battery_timeout_;

  MavState last_state_;
  NavOdom last_odom_;
  BatState last_bat_;

  bool state_received_{false};
  bool odom_received_{false};
  bool battery_received_{false};

  SteadyTP state_received_time_;
  SteadyTP odom_received_time_;
  SteadyTP battery_received_time_;

  std::mutex data_mutex_;

  rclcpp::CallbackGroup::SharedPtr data_group_;
  rclcpp::CallbackGroup::SharedPtr server_group_;
  rclcpp::CallbackGroup::SharedPtr client_group_;

  rclcpp::Subscription<MavState>::SharedPtr state_sub_;
  rclcpp::Subscription<NavOdom>::SharedPtr odom_sub_;
  rclcpp::Subscription<BatState>::SharedPtr battery_sub_;

  rclcpp::Publisher<VehicleState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool link_ok();
  std::string current_mode();
  bool is_armed();

  // [TODO: prawdopodobnie chcemy patrzec na inne rzeczy niz bateria - do
  // ustalenia]
  bool odom_fresh();
  bool battery_fresh();
  bool ready();

  void state_cb(const MavState::SharedPtr msg);
  void odom_cb(const NavOdom::SharedPtr msg);
  void battery_cb(const BatState::SharedPtr msg);

  void publish_state();

  void load_parameters();
  double age_s(const SteadyTP &stamp) const;
};
} // namespace rover_vehicle
