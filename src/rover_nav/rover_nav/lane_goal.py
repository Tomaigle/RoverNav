import math

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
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
from vision_msgs.msg import Detection3DArray  # pyright: ignore[reportAttributeAccessIssue]

from rover_nav.lane_logic import LaneFollower
from rover_nav.mission import Mission
from rover_nav.stops import SignTracker


class LaneGoal(Node):
    def __init__(self) -> None:
        super().__init__("lane_goal")

        period = (
            self.declare_parameter("period", 1.0).get_parameter_value().double_value
        )

        self.behavior_tree = (
            self.declare_parameter("behavior_tree", "")
            .get_parameter_value()
            .string_value
        )

        self.mission = Mission(
            stop_duration=self.declare_parameter("mission.stop_duration", 3.0)
            .get_parameter_value()
            .double_value,
            stop_offset=self.declare_parameter("mission.stop_offset", 0.5)
            .get_parameter_value()
            .double_value,
            lost_timeout=self.declare_parameter("mission.lost_timeout", 1.0)
            .get_parameter_value()
            .double_value,
            approach_distance=self.declare_parameter(
                "mission.approach_distance",
                2.0,
            )
            .get_parameter_value()
            .double_value,
        )

        self.tracker = SignTracker(
            min_hits=self.declare_parameter("signs.min_hits", 3)
            .get_parameter_value()
            .integer_value,
            dedupe_radius=self.declare_parameter("signs.dedupe_radius", 1.5)
            .get_parameter_value()
            .double_value,
            rearm_distance=self.declare_parameter("signs.rearm_distance", 3.0)
            .get_parameter_value()
            .double_value,
            max_side=self.declare_parameter("signs.max_side", 1.5)
            .get_parameter_value()
            .double_value,
            max_behind=self.declare_parameter("signs.max_behind", 0.3)
            .get_parameter_value()
            .double_value,
        )

        self.follower = LaneFollower(
            lookahead=(
                self.declare_parameter("lane_follower.lookahead", 1.5)
                .get_parameter_value()
                .double_value
            ),
            width=self.declare_parameter("lane_follower.width", 1.2)
            .get_parameter_value()
            .double_value,
        )

        self.sending = False
        self.wanted = False

        self.pts = None
        self.pts_time = None
        self.goal_handle = None
        self.goal_pose = None

        self.update_pub = self.create_publisher(PoseStamped, "goal_update", 10)

        self.tf = Buffer()

        self.listener = TransformListener(self.tf, self)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.create_subscription(
            PointCloud2, "/lines/points", self.on_points, qos_profile_sensor_data
        )

        self.speed = math.inf
        self.period = period
        self.last_goal_time = 0.0

        self.create_subscription(
            Detection3DArray, "signs/detections", self.on_detections, 10
        )

        self.create_subscription(
            Odometry, "/odom", self.on_odom, qos_profile_sensor_data
        )

        self.create_timer(0.1, self.tick)

    def on_odom(self, msg) -> None:
        self.speed = abs(msg.twist.twist.linear.x)

    def on_points(self, msg) -> None:
        data = point_cloud2.read_points_numpy(msg, field_names=["x", "y"])
        self.pts = data.reshape(-1, 2)
        self.pts_time = self.get_clock().now()

    def on_detections(self, msg) -> None:
        now = self.get_clock().now().nanoseconds / 1e9
        for det in msg.detections:
            if not det.results or det.results[0].hypothesis.class_id != "stop_sign":
                continue
            header = det.header if det.header.frame_id else msg.header
            src_frame = header.frame_id or "base_link"
            try:
                tf_map_src = self.tf.lookup_transform("map", src_frame, Time())
            except TransformException as e:
                self.get_logger().warn(str(e), throttle_duration_sec=2.0)
                continue

            pose_map = do_transform_pose(pose=det.bbox.center, transform=tf_map_src)
            sx, sy = pose_map.position.x, pose_map.position.y

            self.tracker.observe(sx, sy, now)

    def tick(self) -> None:
        target = None
        if (
            self.pts is not None
            and self.pts_time is not None
            and (self.get_clock().now() - self.pts_time).nanoseconds <= 1e9
        ):
            target = self.follower.update(self.pts)

        now = self.get_clock().now().nanoseconds / 1e9

        tf_map_base = None
        stop = None
        try:
            tf_map_base = self.tf.lookup_transform("map", "base_link", Time())
            t = tf_map_base.transform.translation
            q = tf_map_base.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )
            stop = self.tracker.ahead(t.x, t.y, yaw)
        except TransformException as e:
            self.get_logger().warn(str(e), throttle_duration_sec=2.0)

        previous = self.mission.state
        command = self.mission.update(target, now, stop, self.speed)
        if self.mission.state != previous:
            self.get_logger().info(f"{previous.name} -> {self.mission.state.name}")
        if command.done_sign is not None:
            self.tracker.mark_done(command.done_sign)

        if command.target is None:
            self.stop(self.mission.state.name)
            return

        if target is not None and tf_map_base is not None:
            local = Pose()
            local.position.x = command.target.x
            local.position.y = command.target.y
            local.orientation.z = math.sin(command.target.heading / 2)
            local.orientation.w = math.cos(command.target.heading / 2)

            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose = do_transform_pose(pose=local, transform=tf_map_base)

            self.wanted = True
            if self.goal_handle is not None:
                if now - self.last_goal_time >= self.period:
                    self.update_pub.publish(goal.pose)
                    self.last_goal_time = now
            elif not self.sending:
                if not self.client.server_is_ready():
                    self.get_logger().warn("Nav2 not ready", throttle_duration_sec=2.0)
                    return
                goal.behavior_tree = self.behavior_tree
                self.sending = True
                self.client.send_goal_async(goal).add_done_callback(self.on_accepted)
            if self.goal_pose is None:
                return
            goal.pose.pose = self.goal_pose

    def on_accepted(self, future) -> None:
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

    def on_done(self, handle) -> None:
        if self.goal_handle is handle:
            self.goal_handle = None

    def stop(self, why) -> None:
        self.goal_pose = None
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
