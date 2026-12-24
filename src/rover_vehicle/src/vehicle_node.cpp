#include "rover_vehicle/vehicle_node.hpp"

#include "rclcpp/callback_group.hpp"
#include "rover_vehicle/ackermann_model.hpp"
#include "rover_vehicle/mavros_backend.hpp"

#include <chrono>
#include <rclcpp/logging.hpp>
#include <rclcpp/subscription_options.hpp>
#include <stdexcept>
#include <string>

namespace {
template <typename T> void require_positive(const std::string &name, T value) {
  if (value <= 0) {
    throw std::invalid_argument(name +
                                " must be > 0, got: " + std::to_string(value));
  }
}
} // namespace

namespace rover_vehicle {
Timeouts VehicleNode::read_timeouts() {
  Timeouts t;
  t.odom = declare_parameter("odom_timeout", 1.0);
  t.state = declare_parameter("state_timeout", 3.0);
  t.battery = declare_parameter("battery_timeout", 5.0);

  require_positive("odom_timeout", t.odom);
  require_positive("state_timeout", t.state);
  require_positive("battery_timeout", t.battery);
  return t;
}

void VehicleNode::load_parameters() {
  state_publish_rate_hz_ = declare_parameter("state_publish_rate_hz", 10.0);
  require_positive("state_publish_rate_hz", state_publish_rate_hz_);
}

/**
 * @brief [TODO: change hardcoded params to actual ros params later from config
 * file]
 */
VehicleNode::VehicleNode(const rclcpp::NodeOptions &options)
    : Node("vehicle", options), cache_(read_timeouts()), backend_(*this),
      cmd_mgr_(backend_, cache_, AckermannParams{0.2255, 0.6, 1.0, -0.5, 0.05},
               0.5) {
  load_parameters();

  data_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cmd_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = data_group_;

  rclcpp::SubscriptionOptions cmd_opts;
  cmd_opts.callback_group = cmd_group_;

  state_sub_ = create_subscription<MavState>(
      "/mavros/state", 10,
      [this](MavState::SharedPtr msg) { state_cb(std::move(msg)); }, sub_opts);

  odom_sub_ = create_subscription<NavOdom>(
      "/odom", 10, [this](NavOdom::SharedPtr msg) { odom_cb(std::move(msg)); },
      sub_opts);

  battery_sub_ = create_subscription<BatState>(
      "/mavros/battery", rclcpp::SensorDataQoS(),
      [this](BatState::SharedPtr msg) { battery_cb(std::move(msg)); },
      sub_opts);

  state_pub_ = create_publisher<VehicleState>("/vehicle/state", 10);

  timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / state_publish_rate_hz_),
      [this]() { publish_state(); }, data_group_);

  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::SharedPtr m) {
        cmd_mgr_.set_command(m->linear.x, m->angular.z);
      },
      cmd_opts);
  cmd_timer_ = create_wall_timer(
      std::chrono::milliseconds(50), [this]() { cmd_mgr_.update(); },
      cmd_group_);
}

void VehicleNode::state_cb(const MavState::SharedPtr msg) {
  RCLCPP_INFO_ONCE(get_logger(), "First FC state received");

  const auto prev = cache_.update_state(*msg);
  if (!prev) {
    return;
  }
  if (prev->mode != msg->mode) {
    RCLCPP_INFO(get_logger(), "Mode %s -> %s", prev->mode.c_str(),
                msg->mode.c_str());
  }
  if (prev->connected != msg->connected) {
    RCLCPP_WARN(get_logger(), "FC %s",
                msg->connected ? "connected" : "disconnected");
  }
}

void VehicleNode::odom_cb(const NavOdom::SharedPtr msg) {
  RCLCPP_INFO_ONCE(get_logger(), "First odometry msg received");

  if (msg->child_frame_id.empty() or msg->header.frame_id.empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid odom");
    return;
  }
  cache_.update_odom(*msg);
}

void VehicleNode::battery_cb(const BatState::SharedPtr msg) {
  RCLCPP_INFO_ONCE(get_logger(), "First battery msg received");
  cache_.update_battery(*msg);
}

//[TODO: jak chcemy odom valid to przydaloby sie lepszy estymator albo do
// wyjebana]
void VehicleNode::publish_state() {
  const Snapshot s = cache_.snapshot();

  VehicleState msg;
  msg.header.stamp = now();

  msg.connected = s.link_ok;
  msg.armed = s.armed();
  msg.mode = s.state.mode;
  msg.ready = s.ready();

  msg.odom_valid = s.odom_ok;
  msg.odom = s.odom;
  msg.battery_valid = s.battery_ok;
  msg.battery = s.battery;

  msg.state_age = s.state_age;
  msg.odom_age = s.odom_age;
  msg.battery_age = s.battery_age;

  state_pub_->publish(msg);
}
} // namespace rover_vehicle
