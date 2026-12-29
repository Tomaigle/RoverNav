# The track_edges nodes on the RC rover. Their thresholds are in metres of the full-size track, so every
# node works in that scale: inputs are multiplied by `scale`, published points are divided by it.
import math

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image

import edge_detection as detection
from closed_branch_node import ClosedBranchNode
from edge_detector_node import EdgeDetectorNode
from line_memory_node import LineMemoryNode

SCALE = 10.6 / 1.2  # full-size lane width / rover lane width


def to_array(msg):
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    return rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)


def level_warp(k, pitch):
    """Homography from a camera pitched down by `pitch` to a level camera at the same place."""
    c, s = math.cos(pitch), math.sin(pitch)
    rotation = np.array(((1, 0, 0), (0, c, s), (0, -s, c)))
    return k @ rotation @ np.linalg.inv(k)


class RoverEdgeNode(EdgeDetectorNode):
    def __init__(self):
        self.warp = None
        super().__init__()
        self.scale = self.declare_parameter("scale", SCALE).value
        self.pitch = self.declare_parameter("camera_pitch", 0.2618).value
        height = self.declare_parameter("camera_height_m", 0.4775).value
        detection.CAMERA_HEIGHT = height * self.scale

    def on_camera_info(self, msg):
        super().on_camera_info(msg)
        if msg.k[0] > 0:
            self.warp = level_warp(np.array(msg.k).reshape(3, 3), self.pitch)

    def on_image(self, msg):
        if self.warp is None or not (msg.width and msg.height) or msg.encoding not in ("bgr8", "rgb8"):
            return
        level = cv2.warpPerspective(to_array(msg).copy(), self.warp, (msg.width, msg.height))
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding=msg.encoding, step=3 * msg.width)
        out.data = level.tobytes()
        super().on_image(out)

    def publish_cloud(self, stamp, left, right):
        super().publish_cloud(stamp, left[::5] / self.scale, right[::5] / self.scale)


class RoverLineMemoryNode(LineMemoryNode):
    def __init__(self):
        super().__init__()
        self.scale = self.declare_parameter("scale", SCALE).value

    def on_odometry(self, msg):
        super().on_odometry(msg)
        x, y, yaw = self.pose
        self.pose = (x * self.scale, y * self.scale, yaw)

    def process(self, header, left, right):
        super().process(header, left * self.scale, right * self.scale)

    def publish_cloud(self, header, left, right):
        left, right = np.asarray(left).reshape(-1, 2), np.asarray(right).reshape(-1, 2)
        super().publish_cloud(header, left / self.scale, right / self.scale)


class ScaledMonitor:
    """ClosedBranchMonitor fed with rover metres."""

    def __init__(self, monitor, scale):
        self.monitor, self.scale = monitor, scale

    def move(self, distance, yaw):
        self.monitor.move(distance * self.scale, yaw)

    def observe(self, t, obstacles):
        self.monitor.observe(t, obstacles * self.scale)

    def filter(self, line_points):
        scaled = line_points * self.scale
        visible, barrier = self.monitor.filter(scaled)
        kept = {tuple(p) for p in visible.tolist()}
        mask = np.array([tuple(p) in kept for p in scaled.tolist()], bool)
        return line_points[mask], barrier / self.scale


class RoverClosedBranchNode(ClosedBranchNode):
    def __init__(self):
        super().__init__()
        self.monitor = ScaledMonitor(self.monitor, self.declare_parameter("scale", SCALE).value)


def run(node_class):
    rclpy.init()
    try:
        rclpy.spin(node_class())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():  # errors raised while ROS is shutting down are not interesting
            raise


def edge_detector():
    run(RoverEdgeNode)


def line_memory():
    run(RoverLineMemoryNode)


def closed_branch():
    run(RoverClosedBranchNode)
