#include "rover_vehicle/vehicle_node.hpp"

#include "rclcpp/callback_group.hpp"

#include <chrono>
#include <mutex>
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
void VehicleNode::load_parameters() {
  state_publish_rate_hz_ = declare_parameter("state_publish_rate_hz", 10.0);
  odom_timeout_ = declare_parameter("odom_timeout", 1.0);
  state_timeout_ = declare_parameter("state_timeout", 2.0);
  battery_timeout_ = declare_parameter("battery_timeout", 5.0);

  require_positive("state_publish_rate_hz", state_publish_rate_hz_);
  require_positive("odom_timeout", odom_timeout_);
  require_positive("state_timeout", state_timeout_);
  require_positive("battery_timeout", battery_timeout_);
}

VehicleNode::VehicleNode(const rclcpp::NodeOptions &options)
    : Node("vehicle", options) {
  load_parameters();

  data_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  server_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  client_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = data_group_;

  state_sub_ = create_subscription<MavState>(
      "/mavros/state", 10,
      [this](MavState::SharedPtr msg) { state_cb(std::move(msg)); }, sub_opts);

  odom_sub_ = create_subscription<NavOdom>(
      "/odom", 10, [this](NavOdom::SharedPtr msg) { odom_cb(std::move(msg)); },
      sub_opts);

  battery_sub_ = create_subscription<BatState>(
      "/mavros/battery", 10,
      [this](BatState::SharedPtr msg) { battery_cb(std::move(msg)); },
      sub_opts);

  state_pub_ = create_publisher<VehicleState>("/vehicle/state", 10);

  timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / state_publish_rate_hz_),
      [this]() { publish_state(); }, data_group_);
}

void VehicleNode::state_cb(const MavState::SharedPtr msg) {
  RCLCPP_INFO_ONCE(this->get_logger(), "First FC state received");

  std::lock_guard<std::mutex> lock(data_mutex_);

  if (state_received_ and last_state_.mode != msg->mode) {
    RCLCPP_INFO(this->get_logger(), "Mode %s -> %s", last_state_.mode.c_str(),
                msg->mode.c_str());
  }

  if (state_received_ and last_state_.connected != msg->connected) {
    RCLCPP_WARN(this->get_logger(), "FC %s",
                msg->connected ? "connected" : "disconnected");
  }

  last_state_ = *msg;
  state_received_ = true;
  state_received_time_ = std::chrono::steady_clock::now();
}

void VehicleNode::odom_cb(const NavOdom::SharedPtr msg) {
  RCLCPP_INFO_ONCE(this->get_logger(), "First odometry msg received");

  std::lock_guard<std::mutex> lock(data_mutex_);

  if (msg->child_frame_id.empty() or msg->header.frame_id.empty()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Invalid odom");
    return;
  }
  last_odom_ = *msg;
  odom_received_ = true;
  odom_received_time_ = std::chrono::steady_clock::now();
}

void VehicleNode::battery_cb(const BatState::SharedPtr msg) {
  RCLCPP_INFO_ONCE(this->get_logger(), "First battery msg received");

  std::lock_guard<std::mutex> lock(data_mutex_);
  last_bat_ = *msg;
  battery_received_ = true;
  battery_received_time_ = std::chrono::steady_clock::now();
}

bool VehicleNode::odom_fresh() {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return odom_received_ and age_s(odom_received_time_) < odom_timeout_;
}

bool VehicleNode::battery_fresh() {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return battery_received_ and age_s(battery_received_time_) < battery_timeout_;
}

bool VehicleNode::ready() {
  return link_ok() and is_armed() and odom_fresh() and battery_fresh();
}

std::string VehicleNode::current_mode() {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_state_.mode;
}

bool VehicleNode::link_ok() {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_state_.connected and age_s(state_received_time_) < state_timeout_;
}

bool VehicleNode::is_armed() {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_state_.armed;
}

//[TODO: jak chcemy odom valid to przydaloby sie lepszy estymator albo do
// wyjebana]

void VehicleNode::publish_state() {
  MavState state;
  NavOdom odom;
  BatState bat;
  SteadyTP state_time;
  SteadyTP odom_time;
  SteadyTP bat_time;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    state = last_state_;
    odom = last_odom_;
    bat = last_bat_;
    state_time = state_received_time_;
    odom_time = odom_received_time_;
    bat_time = battery_received_time_;
  }

  VehicleState msg;

  msg.header.stamp = now();
  msg.header.frame_id = "map";

  msg.connected = state.connected;
  msg.armed = state.armed;
  msg.mode = state.mode;

  msg.ready = ready();
  msg.odom_valid = odom_fresh();

  msg.state_age = age_s(state_time);
}

double VehicleNode::age_s(const SteadyTP &t) const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - t)
      .count();
}
} // namespace rover_vehicle
