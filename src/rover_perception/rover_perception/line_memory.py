"""Track edges of single frames (lines/raw) -> edges stabilised over time (lines/memory)."""

import math

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import Image, PointCloud2

from rover_perception.node_tools import (
    declare_scale,
    make_cloud,
    read_cloud,
    to_seconds,
)
from rover_perception.track_edges.line_memory import LineMemory
from rover_perception.track_edges.point_densify import densify


class LineMemoryNode(Node):
    def __init__(self):
        super().__init__("line_memory")
        self.scale = declare_scale(self)
        # hold time <= 0: automatic (0.15 s without odometry, 0.5 s with it)
        self.hold_time = self.declare_parameter("hold_time", 0.0).value
        self.memory = LineMemory(
            new_weight=0.6,
            max_slope=self.declare_parameter("max_slope", 1.0).value,
            min_separation=self.declare_parameter("min_separation", 4.0).value,
        )
        self.last_time = None
        self.pose = None
        self.previous_pose = None
        self.cloud_pub = self.create_publisher(
            PointCloud2, "lines/memory", qos_profile_sensor_data
        )
        self.top_view_pub = self.create_publisher(Image, "lines/top_view", 5)
        self.create_subscription(
            PointCloud2, "lines/raw", self.on_lines, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, "/odom", self.on_odom, qos_profile_sensor_data
        )

    def on_odom(self, msg):
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x * self.scale, p.y * self.scale, yaw)

    def motion(self):
        """Car motion since the previous frame, in the frame of the previous pose."""
        previous, self.previous_pose = self.previous_pose, self.pose
        if previous is None or self.pose is None:
            return None
        (x0, y0, yaw0), (x1, y1, yaw1) = previous, self.pose
        cos, sin = math.cos(yaw0), math.sin(yaw0)
        return (
            cos * (x1 - x0) + sin * (y1 - y0),
            -sin * (x1 - x0) + cos * (y1 - y0),
            (yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi,
        )

    def on_lines(self, msg):
        points, side = read_cloud(msg)
        points *= self.scale
        now = to_seconds(msg.header.stamp)
        dt = 0.1 if self.last_time is None else now - self.last_time
        if not 0 <= dt <= 1.0:
            self.memory.reset()
            dt = 0.1
        self.last_time = now
        self.memory.hold_time = (
            self.hold_time
            if self.hold_time > 0
            else (0.15 if self.pose is None else 0.5)
        )
        left, right = self.memory.update(
            points[side > 0], points[side < 0], dt, self.motion()
        )

        if self.top_view_pub.get_subscription_count():
            self.top_view_pub.publish(self.top_view(msg.header, left, right))

        # Nav2 needs a point at least every 10 cm of the real ground
        step = 0.1 * self.scale
        left, right = densify(left, step), densify(right, step)
        side = np.repeat((1.0, -1.0), (len(left), len(right)))
        self.cloud_pub.publish(
            make_cloud(msg.header, np.vstack((left, right)) / self.scale, side)
        )

    def top_view(self, header, left, right):
        # 15 m ahead, 8 m to each side (full-size track), car at the bottom
        canvas = np.zeros((480, 512, 3), np.uint8)
        for x in (5, 10, 15):
            cv2.line(canvas, (0, 479 - x * 31), (511, 479 - x * 31), (60, 60, 60), 1)
            cv2.putText(
                canvas,
                f"{x / self.scale:.1f} m",
                (4, 475 - x * 31),
                0,
                0.5,
                (120, 120, 120),
                1,
            )
        cv2.rectangle(canvas, (244, 462), (268, 479), (255, 255, 255), -1)
        for line, colour in ((left, (0, 255, 255)), (right, (255, 0, 255))):
            for x, y in line:
                cv2.circle(
                    canvas, (int(256 - y * 32), int(479 - x * 31)), 3, colour, -1
                )
        msg = Image(header=header, height=480, width=512, encoding="bgr8", step=3 * 512)
        msg.data = canvas.tobytes()
        return msg


def main():
    rclpy.init()
    node = LineMemoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
