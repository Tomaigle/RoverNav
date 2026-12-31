#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <memory>
#include "rover_odom/odom_filter.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/utilities.hpp>
#include "rover_odom/odom_filter.hpp"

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
  void odom_cb(const NavOdom::SharedPtr & msg);

  void publish_tf(const NavOdom & out);
};
}
