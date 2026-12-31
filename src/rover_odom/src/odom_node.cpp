#include <diagnostic_updater/diagnostic_updater.hpp>
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp" // IWYU pragma: keep
#include "rover_odom/odom_node.hpp"
#include "rover_odom/odom_filter.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include <cmath>
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <memory>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/utilities.hpp>
#include <stdexcept>
#include <string>

namespace rover_odom
{

Config OdomNode::read_config()
{
  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;
  Config c{};

  c.max_age = declare_parameter("filter.max_age", c.max_age, ro);
  c.quat_tol = declare_parameter("filter.quat_tol", c.quat_tol, ro);
  c.restart_gap = declare_parameter("filter.restart_gap", c.restart_gap, ro);

  if (!std::isfinite(c.max_age) or c.max_age < 0) {
    throw std::invalid_argument("max age must be >= 0, got " + std::to_string(c.max_age));
  }

  if (!std::isfinite(c.quat_tol) or c.quat_tol <= 0) {
    throw std::invalid_argument("quat_tol must be > 0, got " + std::to_string(c.quat_tol));
  }

  if (!std::isfinite(c.restart_gap) or c.restart_gap < 0) {
    throw std::invalid_argument("restart_gap must be >= 0, got " + std::to_string(c.restart_gap));
  }

  return c;
}

OdomNode::OdomNode()
: Node("odom"), filter_(read_config())
{
  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;
  stale_timeout_ = declare_parameter("diag.stale_timeout", 1.0, ro);

  if (!std::isfinite(stale_timeout_) or stale_timeout_ <= 0.0) {
    throw std::invalid_argument("stale_timeout must be > 0, got " +
        std::to_string(stale_timeout_));
  }

  sub_ = create_subscription<NavOdom>(
        "/mavros/local_position/odom", rclcpp::SensorDataQoS(),
    [this](NavOdom::SharedPtr msg) {odom_cb(msg);});

  pub_ = create_publisher<NavOdom>("/odom", 10);

  tf_ = std::make_unique<Tfbd>(*this);

  updater_.setHardwareID("none");
  updater_.add("filter", this, &OdomNode::report);
}

void OdomNode::odom_cb(const NavOdom::SharedPtr & msg)
{
  Sample s{};
  s.stamp_s = rclcpp::Time(msg->header.stamp).seconds();

  s.x = msg->pose.pose.position.x;
  s.y = msg->pose.pose.position.y;
  s.z = msg->pose.pose.position.z;

  s.qx = msg->pose.pose.orientation.x;
  s.qy = msg->pose.pose.orientation.y;
  s.qz = msg->pose.pose.orientation.z;
  s.qw = msg->pose.pose.orientation.w;

  s.vx = msg->twist.twist.linear.x;
  s.vy = msg->twist.twist.linear.y;
  s.vz = msg->twist.twist.linear.z;

  s.wx = msg->twist.twist.angular.x;
  s.wy = msg->twist.twist.angular.y;
  s.wz = msg->twist.twist.angular.z;

  const rclcpp::Time now_the_var = now();
  if (now_the_var.nanoseconds() == 0) {
    return;
  }
  Result result = filter_.update(s, now_the_var.seconds());

  if (result.reject != Reject::None) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Odom sample rejected: %s",
        to_string(result.reject));
    ++rejected_count_;
    return;
  }

  ++accepted_count_;
  last_accepted_time_ = now_the_var;

  NavOdom out = *msg;
  out.header.frame_id = "odom";
  out.child_frame_id = "base_link";

  out.header.stamp = now_the_var;

  out.pose.pose.position.x = result.sample.x;
  out.pose.pose.position.y = result.sample.y;
  out.pose.pose.position.z = result.sample.z;

  out.pose.pose.orientation.x = result.sample.qx;
  out.pose.pose.orientation.y = result.sample.qy;
  out.pose.pose.orientation.z = result.sample.qz;
  out.pose.pose.orientation.w = result.sample.qw;

  out.twist.twist.linear.x = result.sample.vx;
  out.twist.twist.linear.y = result.sample.vy;
  out.twist.twist.linear.z = result.sample.vz;

  out.twist.twist.angular.x = result.sample.wx;
  out.twist.twist.angular.y = result.sample.wy;
  out.twist.twist.angular.z = result.sample.wz;


  pub_->publish(out);
  publish_tf(out);
}

void OdomNode::publish_tf(const NavOdom & out)
{
  geometry_msgs::msg::TransformStamped t;
  t.header = out.header;
  t.child_frame_id = out.child_frame_id;

  t.transform.translation.x = out.pose.pose.position.x;
  t.transform.translation.y = out.pose.pose.position.y;
  t.transform.translation.z = out.pose.pose.position.z;
  t.transform.rotation = out.pose.pose.orientation;

  tf_->sendTransform(t);
}

void OdomNode::report(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using Status = diagnostic_msgs::msg::DiagnosticStatus;

  stat.add("accepted", accepted_count_);
  stat.add("rejected", rejected_count_);

  const bool new_rejects = rejected_count_ > last_rejected_count_;
  last_rejected_count_ = rejected_count_;

  if (!last_accepted_time_ or (now() - last_accepted_time_.value()).seconds() > stale_timeout_) {
    stat.summary(Status::ERROR, "Stale or no data");
  } else if (new_rejects) {
    stat.summary(Status::WARN, "Msgs rejected");
  } else {
    stat.summary(Status::OK, "ok");
  }
}
}
