#pragma once

#include "nav_msgs/msg/odometry.hpp"
#include "rover_odom/odom_filter.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include <cstdint>
#include <diagnostic_updater/diagnostic_status_wrapper.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <optional>
#include <rclcpp/publisher.hpp>
#include <memory>
#include "rclcpp/rclcpp.hpp" // IWYU pragma: keep


namespace rover_odom
{
using NavOdom = nav_msgs::msg::Odometry;
using Tfbd = tf2_ros::TransformBroadcaster;

class OdomNode : public rclcpp::Node {
public:
  explicit OdomNode();

private:
  rclcpp::Subscription<NavOdom>::SharedPtr sub_;
  rclcpp::Publisher<NavOdom>::SharedPtr pub_;
  std::unique_ptr<Tfbd> tf_;
  OdomFilter filter_;

  diagnostic_updater::Updater updater_{this};
  void report(diagnostic_updater::DiagnosticStatusWrapper & stat);
  uint64_t accepted_count_{0};
  uint64_t rejected_count_{0};
  uint64_t last_rejected_count_{0};
  std::optional<rclcpp::Time> last_accepted_time_;
  double stale_timeout_;

  Config read_config();

  void odom_cb(const NavOdom::SharedPtr & msg);
  void publish_tf(const NavOdom & out);
};
}
