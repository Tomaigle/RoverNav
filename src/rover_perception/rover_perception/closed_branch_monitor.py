"""
Hide track edges behind a barrier and add the barrier as an edge.

lines/memory + /scan + /odom -> /lines/points, the topic lane_goal and Nav2 read.
"""

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import LaserScan, PointCloud2

from rover_perception.node_tools import (
    FixedTransforms,
    declare_scale,
    make_cloud,
    read_cloud,
    to_seconds,
)
from rover_perception.track_edges.closed_branch import ClosedBranchMonitor


class ClosedBranchMonitorNode(Node):
    def __init__(self):
        super().__init__("closed_branch_monitor")
        self.scale = declare_scale(self)
        self.max_range = self.declare_parameter("max_range", 1.4).value
        self.monitor = ClosedBranchMonitor(
            keep_s=self.declare_parameter("keep_s", 4.0).value
        )
        self.transforms = FixedTransforms(self)
        self.last_odom = None
        self.cloud_pub = self.create_publisher(
            PointCloud2, "/lines/points", qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2, "lines/memory", self.on_lines, qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan, "/scan", self.on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, "/odom", self.on_odom, qos_profile_sensor_data
        )

    def on_odom(self, msg):
        now = to_seconds(msg.header.stamp)
        if self.last_odom is not None and 0 < now - self.last_odom < 0.5:
            dt = now - self.last_odom
            twist = msg.twist.twist
            self.monitor.move(twist.linear.x * dt * self.scale, twist.angular.z * dt)
        self.last_odom = now

    def on_scan(self, msg):
        pose = self.transforms.to_base(msg.header.frame_id)
        if pose is None:
            return
        rotation, position = pose
        ranges = np.asarray(msg.ranges, np.float32)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        ok = (
            np.isfinite(ranges)
            & (ranges > msg.range_min)
            & (ranges < min(msg.range_max, self.max_range))
        )
        beams = np.column_stack(
            (ranges * np.cos(angles), ranges * np.sin(angles), np.zeros(len(ranges)))
        )[ok]
        points = (beams @ rotation.T + position)[:, :2]
        self.monitor.observe(
            to_seconds(msg.header.stamp), points[points[:, 0] > 0] * self.scale
        )

    def on_lines(self, msg):
        points, side = read_cloud(msg)
        visible, barrier = self.monitor.visible(points * self.scale)
        out = np.concatenate((points[visible], barrier / self.scale))
        out_side = np.concatenate((side[visible], np.zeros(len(barrier))))
        self.cloud_pub.publish(make_cloud(msg.header, out, out_side))


def main():
    rclpy.init()
    node = ClosedBranchMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
