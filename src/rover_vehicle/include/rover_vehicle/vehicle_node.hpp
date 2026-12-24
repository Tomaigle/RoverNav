#pragma once

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/timer.hpp"

#include "rover_interfaces/msg/vehicle_state.hpp"
#include "rover_vehicle/command_manager.hpp"
#include "rover_vehicle/mavros_backend.hpp"
#include "rover_vehicle/vehicle_state.hpp"

namespace rover_vehicle {
using VehicleState = rover_interfaces::msg::VehicleState;

class VehicleNode : public rclcpp::Node {
public:
  explicit VehicleNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  double state_publish_rate_hz_;

  VehicleStateCache cache_;
  MavrosBackend backend_;
  CommandManager cmd_mgr_;

  rclcpp::CallbackGroup::SharedPtr data_group_;
  rclcpp::CallbackGroup::SharedPtr cmd_group_;

  rclcpp::Subscription<MavState>::SharedPtr state_sub_;
  rclcpp::Subscription<NavOdom>::SharedPtr odom_sub_;
  rclcpp::Subscription<BatState>::SharedPtr battery_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

  rclcpp::Publisher<VehicleState>::SharedPtr state_pub_;

  rclcpp::TimerBase::SharedPtr cmd_timer_;
  rclcpp::TimerBase::SharedPtr timer_;

  // [TODO: prawdopodobnie chcemy patrzec na inne rzeczy niz bateria - do
  // ustalenia]
  Timeouts read_timeouts();
  void load_parameters();

  void state_cb(const MavState::SharedPtr msg);
  void odom_cb(const NavOdom::SharedPtr msg);
  void battery_cb(const BatState::SharedPtr msg);

  void publish_state();
};
} // namespace rover_vehicle
