#!/usr/bin/env python3
"""Rolling goal: walk forward between the detected lines and send Nav2 a goal there."""

import math

import numpy as np
import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


def walk_lane(pts, lookahead, half_width, step=0.25, slab=0.15):
    """(N, 2) line points in base_link -> (x, y, heading, half_width) or None.

    Step forward from the rover. At each step, look sideways for the nearest line
    on the left and on the right, and move the centre between them.
    """
    pos = np.zeros(2)
    heading = 0.0
    travelled = 0.0
    last_seen = 0.0
    while travelled < lookahead - 1e-6:
        fwd = np.array([math.cos(heading), math.sin(heading)])
        left = np.array([-fwd[1], fwd[0]])
        ahead = pos + step * fwd
        rel = pts - ahead
        along, side = rel @ fwd, rel @ left
        near = side[(np.abs(along) < slab) & (np.abs(side) < 2 * half_width)]
        l_hits, r_hits = near[near > 0], near[near <= 0]
        shift = None
        if len(l_hits) and len(r_hits):
            l, r = l_hits.min(), r_hits.max()
            if 1.4 * half_width < l - r < 2.6 * half_width:
                half_width = 0.8 * half_width + 0.2 * (l - r) / 2
                shift = (l + r) / 2
        if shift is None and (len(l_hits) or len(r_hits)):
            # one line only: stay half a lane away from it
            if len(l_hits) and (not len(r_hits) or l_hits.min() < -r_hits.max()):
                shift = l_hits.min() - half_width
            else:
                shift = r_hits.max() + half_width
        new = ahead
        if shift is not None:
            new = ahead + np.clip(shift, -0.6 * step, 0.6 * step) * left
            last_seen = travelled
        elif travelled - last_seen > 0.75:
            break  # ran out of lines
        d = new - pos
        heading = math.atan2(d[1], d[0])
        travelled += step
        pos = new
    if last_seen < 0.5:
        return None
    return float(pos[0]), float(pos[1]), heading, half_width


class LaneGoal(Node):
    def __init__(self):
        super().__init__("lane_goal")
        self.lookahead = self.declare_parameter("lookahead", 1.5).value
        self.half_width = self.declare_parameter("width", 1.2).value / 2
        self.period = self.declare_parameter("period", 1.0).value

        self.pts = None
        self.pts_time = None
        self.goal_handle = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.create_subscription(
            PointCloud2, "/lines/points", self.on_points, qos_profile_sensor_data
        )
        self.create_timer(self.period, self.tick)

    def on_points(self, msg):
        data = point_cloud2.read_points_numpy(msg, field_names=("x", "y"))
        self.pts = data.reshape(-1, 2)
        self.pts_time = self.get_clock().now()

    def tick(self):
        if (
            self.pts is None
            or (self.get_clock().now() - self.pts_time).nanoseconds > 1e9
        ):
            self.stop("no line data")
            return
        result = walk_lane(self.pts, self.lookahead, self.half_width)
        if result is None:
            self.stop("no lines ahead")
            return
        x, y, heading, _ = result
        try:
            t = self.tf.lookup_transform("map", "base_link", Time()).transform
        except TransformException as e:
            self.get_logger().warn(str(e), throttle_duration_sec=2.0)
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = t.translation.x + c * x - s * y
        goal.pose.pose.position.y = t.translation.y + s * x + c * y
        goal.pose.pose.orientation.z = math.sin((yaw + heading) / 2)
        goal.pose.pose.orientation.w = math.cos((yaw + heading) / 2)
        if not self.client.server_is_ready():
            self.get_logger().warn("Nav2 not ready", throttle_duration_sec=2.0)
            return
        p = goal.pose.pose.position
        self.get_logger().info(
            f"goal map ({p.x:.2f}, {p.y:.2f}), ahead {x:.2f}, left {y:.2f}",
            throttle_duration_sec=1.0,
        )
        self.client.send_goal_async(goal).add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        handle = future.result()
        if handle.accepted:
            self.goal_handle = handle
        else:
            self.get_logger().warn("goal rejected by Nav2", throttle_duration_sec=2.0)

    def stop(self, why):
        self.get_logger().warn(why, throttle_duration_sec=2.0)
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None


def main():
    # keep the context alive on Ctrl+C, so the goal can still be cancelled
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
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
