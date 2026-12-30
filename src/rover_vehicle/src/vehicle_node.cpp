#include <chrono>
#include <limits>
#include <stdexcept>
#include <string>

#include "rclcpp/callback_group.hpp"
#include <rclcpp/logging.hpp>
#include <rclcpp/subscription_options.hpp>

#include "rover_vehicle/ackermann_model.hpp"
#include "rover_vehicle/mavros_backend.hpp"
#include "rover_vehicle/vehicle_node.hpp"

namespace
{
template<typename T> void require_positive(const std::string & name, T value)
{
  if (value <= 0) {
    throw std::invalid_argument(name +
                                " must be > 0, got: " + std::to_string(value));
  }
}
} // namespace

namespace rover_vehicle
{

Timeouts VehicleNode::read_timeouts()
{
  Timeouts t{};
  t.odom = declare_parameter("timeouts.odom_timeout", 0.5);
  t.state = declare_parameter("timeouts.state_timeout", 3.0);
  t.battery = declare_parameter("timeouts.battery_timeout", 5.0);

  require_positive("timeouts.odom_timeout", t.odom);
  require_positive("timeouts.state_timeout", t.state);
  require_positive("timeouts.battery_timeout", t.battery);
  return t;
}

AckermannParams VehicleNode::read_ackermann_params()
{
  AckermannParams p{};
  p.wheelbase = declare_parameter("ackermann.wheelbase", 0.2255);
  p.max_steer = declare_parameter("ackermann.max_steer", 0.6);
  p.max_speed = declare_parameter("ackermann.max_speed", 1.0);
  p.max_reverse = declare_parameter("ackermann.max_reverse", -0.5);
  p.v_min = declare_parameter("ackermann.v_min", 0.05);

  require_positive("ackermann.wheelbase", p.wheelbase);
  require_positive("ackermann.max_steer", p.max_steer);
  require_positive("ackermann.max_speed", p.max_speed);
  if (p.max_reverse > 0.0) {
    throw std::invalid_argument("ackermann.mav_reverse must be <= 0, got: " +
        std::to_string(p.max_reverse));
  }

  return p;
}

double VehicleNode::read_cmd_timeout()
{
  const double timeout = declare_parameter("cmd_mgr.cmd_timeout", 0.5);
  require_positive("cmd_mgr.cmd_timeout", timeout);
  return timeout;
}

VehicleNode::VehicleNode(const rclcpp::NodeOptions & options)
: Node("vehicle", options), cache_(read_timeouts()), backend_(*this),
  cmd_mgr_(backend_, cache_, read_ackermann_params(),
    read_cmd_timeout(), get_logger(), get_clock())
{
  state_publish_rate_ = declare_parameter("state_publish_rate", 10.0);
  require_positive("state_publish_rate", state_publish_rate_);
  cmd_rate_ = declare_parameter("cmd_mgr.cmd_rate", 20.0);
  require_positive("cmd_mgr.cmd_rate", state_publish_rate_);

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
    [this](MavState::SharedPtr msg) {state_cb(std::move(msg));}, sub_opts);

  odom_sub_ = create_subscription<NavOdom>(
      "/odom", 10, [this](NavOdom::SharedPtr msg) {odom_cb(std::move(msg));},
      sub_opts);

  battery_sub_ = create_subscription<BatState>(
      "/mavros/battery", rclcpp::SensorDataQoS(),
    [this](BatState::SharedPtr msg) {battery_cb(std::move(msg));},
      sub_opts);

  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
    [this](geometry_msgs::msg::Twist::SharedPtr m) {
      cmd_mgr_.set_command(m->linear.x, m->angular.z);
      },
      cmd_opts);

  state_pub_ = create_publisher<VehicleState>("/vehicle/state", 10);

  timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / state_publish_rate_),
    [this]() {publish_state();}, cmd_group_);

  cmd_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / cmd_rate_), [this]() {cmd_mgr_.update();},
      cmd_group_);
}

void VehicleNode::state_cb(const MavState::SharedPtr msg)
{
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

void VehicleNode::odom_cb(const NavOdom::SharedPtr msg)
{
  RCLCPP_INFO_ONCE(get_logger(), "First odometry msg received");

  if (msg->child_frame_id.empty() or msg->header.frame_id.empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid odom");
    return;
  }
  cache_.update_odom(*msg);
}

void VehicleNode::battery_cb(const BatState::SharedPtr msg)
{
  RCLCPP_INFO_ONCE(get_logger(), "First battery msg received");
  cache_.update_battery(*msg);
}

void VehicleNode::publish_state()
{
  const Snapshot s = cache_.snapshot();
  const auto & cmd = cmd_mgr_.status();
  constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

  VehicleState msg {};

  msg.header.stamp = now();
  msg.blocker = s.blocker();
  msg.blocker_name = blocker_name(s.blocker());
  msg.mode = s.state.mode;
  msg.armed = s.armed();
  msg.cmd_active = cmd.active;
  msg.cmd_limited = cmd.limited;
  msg.cmd_speed = cmd.sent.speed;
  msg.cmd_yaw_rate = cmd.sent.yaw_rate;
  msg.speed = s.odom_ok ? s.odom.twist.twist.linear.x : kNaN;
  msg.yaw_rate = s.odom_ok ? s.odom.twist.twist.angular.z : kNaN;
  msg.battery_voltage = s.battery_ok ? s.battery.voltage : kNaN;
  msg.odom_age = s.odom_age;


  state_pub_->publish(msg);
}
} // namespace rover_vehicle
