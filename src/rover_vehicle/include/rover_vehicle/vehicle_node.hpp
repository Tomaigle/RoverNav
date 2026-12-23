#pragma once

#include "rclcpp/rclcpp.hpp"

#include <rclcpp/callback_group.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>

#include "rover_interfaces/msg/vehicle_state.hpp"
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

  rclcpp::CallbackGroup::SharedPtr data_group_;
  rclcpp::CallbackGroup::SharedPtr server_group_;
  rclcpp::CallbackGroup::SharedPtr client_group_;

  rclcpp::Subscription<MavState>::SharedPtr state_sub_;
  rclcpp::Subscription<NavOdom>::SharedPtr odom_sub_;
  rclcpp::Subscription<BatState>::SharedPtr battery_sub_;

  rclcpp::Publisher<VehicleState>::SharedPtr state_pub_;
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
