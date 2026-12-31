#include "rover_odom/odom_node.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "rclcpp/rclcpp.hpp"
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <memory>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/utilities.hpp>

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

namespace rover_odom
{

Config OdomNode::read_config()
{
  Config c{};

  c.max_age = declare_parameter("filter.max_age", 0.5);
  c.quat_tol = declare_parameter("filter.quat_tol", 0.01);
  c.restart_gap = declare_parameter("filter.restart_gap", 1.0);

  return c;
}

OdomNode::OdomNode()
: Node("odom"), filter_(read_config())
{
  sub_ = create_subscription<NavOdom>(
        "/mavros/local_position/odom", rclcpp::SensorDataQoS(),
    [this](NavOdom::SharedPtr msg) {odom_cb(msg);});

  pub_ = create_publisher<NavOdom>("/odom", 10);

  tf_ = std::make_unique<Tfbd>(*this);


}

void OdomNode::odom_cb(const NavOdom::SharedPtr & msg)
{
  NavOdom out = *msg;
  out.header.stamp = now();
  out.header.frame_id = "odom";
  out.child_frame_id = "base_link";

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
}
