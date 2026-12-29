#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include <memory>
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/utilities.hpp>

class OdomNode : public rclcpp::Node {
  using NavOdom = nav_msgs::msg::Odometry;
  using Tfbd = tf2_ros::TransformBroadcaster;

public:
  OdomNode()
  : Node("odom")
  {
    sub_ = create_subscription<NavOdom>(
        "/mavros/local_position/odom", rclcpp::SensorDataQoS(),
      [this](NavOdom::SharedPtr msg) {odom_cb(msg);});

    pub_ = create_publisher<NavOdom>("/odom", 10);

    tf_ = std::make_unique<Tfbd>(*this);
  }

private:
  rclcpp::Subscription<NavOdom>::SharedPtr sub_;
  rclcpp::Publisher<NavOdom>::SharedPtr pub_;
  std::unique_ptr<Tfbd> tf_;

  void odom_cb(const NavOdom::SharedPtr & msg)
  {
    NavOdom out = *msg;
    out.header.stamp = now();
    out.header.frame_id = "odom";
    out.child_frame_id = "base_link";

    pub_->publish(out);
    publish_tf(out);
  }

  void publish_tf(const NavOdom & out)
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
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomNode>());
  rclcpp::shutdown();
  return 0;
}
