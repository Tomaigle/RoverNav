import math

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient  # pyright: ignore[reportPrivateImportUsage]
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener  # pyright: ignore[reportAttributeAccessIssue]

from rover_nav.lane_logic import LaneFollower
from rover_nav.mission import Mission


class LaneGoal(Node):
    def __init__(self):
        super().__init__("lane_goal")
        lookahead = (
            self.declare_parameter("lookahead", 1.5).get_parameter_value().double_value
        )
        width = self.declare_parameter("width", 1.2).get_parameter_value().double_value
        period = (
            self.declare_parameter("period", 1.0).get_parameter_value().double_value
        )

        self.behavior_tree = (
            self.declare_parameter("behavior_tree", "")
            .get_parameter_value()
            .string_value
        )

        self.update_pub = self.create_publisher(PoseStamped, "goal_update", 10)

        self.sending = False
        self.wanted = False

        self.follower = LaneFollower(width, lookahead)

        self.pts = None
        self.pts_time = None
        self.goal_handle = None

        self.tf = Buffer()

        self.listener = TransformListener(self.tf, self)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.mission = Mission()

        self.create_subscription(
            PointCloud2, "/lines/points", self.on_points, qos_profile_sensor_data
        )
        self.create_timer(period, self.tick)

    def on_points(self, msg):
        data = point_cloud2.read_points_numpy(msg, field_names=["x", "y"])
        self.pts = data.reshape(-1, 2)
        self.pts_time = self.get_clock().now()

    def tick(self):
        target = None
        if (
            self.pts is not None
            and self.pts_time is not None
            and (self.get_clock().now() - self.pts_time).nanoseconds <= 1e9
        ):
            target = self.follower.update(self.pts)

        now = self.get_clock().now().nanoseconds / 1e9
        command = self.mission.update(target, now)

        if command.target is None:
            self.stop(self.mission.state.name)
            return

        try:
            tf = self.tf.lookup_transform("map", "base_link", Time())
        except TransformException as e:
            self.get_logger().warn(str(e), throttle_duration_sec=2.0)
            return

        local = Pose()
        local.position.x = command.target.x
        local.position.y = command.target.y
        local.orientation.z = math.sin(command.target.heading / 2)
        local.orientation.w = math.cos(command.target.heading / 2)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = do_transform_pose(local, tf)

        self.wanted = True
        if self.goal_handle is not None:
            self.update_pub.publish(goal.pose)
        elif not self.sending:
            if not self.client.server_is_ready():
                self.get_logger().warn("Nav2 not ready", throttle_duration_sec=2.0)
                return
            goal.behavior_tree = self.behavior_tree
            self.sending = True
            self.client.send_goal_async(goal).add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        self.sending = False
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn("Goal rejected by nav2", throttle_duration_sec=2.0)
            return
        if not self.wanted:
            handle.cancel_goal_async()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda _: self.on_done(handle))

    def on_done(self, handle):
        if self.goal_handle is handle:
            self.goal_handle = None

    def stop(self, why):
        self.wanted = False
        self.get_logger().warn(why, throttle_duration_sec=2.0)
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LaneGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop("stopping")
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
