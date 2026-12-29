# ROS 2 node: edge memory. Input: /track_edges (optionally /odom, and the image to detect scene cuts).
# Output: /track_edges_memory (same fields), /track_edges_memory_top_view (top view), /track_edges_memory_overlay (overlay).
import array
import math
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud2, PointField
import edge_detection as detection
from line_memory import LineMemory, is_scene_cut
from point_densify import densify


def to_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class LineMemoryNode(Node):
    FIELDS = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(("x", "y", "z", "side"))]

    def __init__(self):
        super().__init__("line_memory")
        # hold time <= 0: automatic (0.15 s without odometry, 0.5 s with it)
        self.hold_time = self.declare_parameter("hold_time", 0.0).value
        self.cut_threshold = self.declare_parameter("cut_threshold", 15.0).value
        self.memory = LineMemory(new_weight=0.6, max_slope=self.declare_parameter("max_slope", 1.0).value,
                                 min_separation=self.declare_parameter("min_separation", 4.0).value)
        self.last_time = self.cut_time = self.last_cloud = None
        self.pose = self.previous_pose = self.thumbnail = None
        self.cloud_publisher = self.create_publisher(PointCloud2, "track_edges_memory", qos_profile_sensor_data)
        self.top_view_publisher = self.create_publisher(Image, "track_edges_memory_top_view", 10)
        # remembered lines drawn on the camera video
        detection.CAMERA_HEIGHT = self.declare_parameter("camera_height", 1.0).value
        self.overlay_publisher = self.create_publisher(Image, "track_edges_memory_overlay", 10)
        self.frame = None
        self.create_subscription(PointCloud2, "track_edges", self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom", self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(Image, "image", self.on_image, qos_profile_sensor_data)

    def on_odometry(self, msg):
        q, position = msg.pose.pose.orientation, msg.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (position.x, position.y, yaw)

    def on_image(self, msg):
        if not (msg.width and msg.height) or msg.encoding not in ("bgr8", "rgb8"):
            return
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        self.frame = image if msg.encoding == "bgr8" else image[:, :, ::-1]
        thumbnail = cv2.resize(image, (32, 20), interpolation=cv2.INTER_AREA).astype(np.float32).mean(2)
        if is_scene_cut(self.thumbnail, thumbnail, self.cut_threshold):
            self.cut_time = to_seconds(msg.header.stamp)
            self.get_logger().info("scene cut in the video: clearing memory")
            self.memory.reset()
            self.last_time = None
            # the cloud of this frame may have arrived before the image
            if self.last_cloud is not None and abs(to_seconds(self.last_cloud[0].stamp) - self.cut_time) < 1e-4:
                self.process(*self.last_cloud)
            self.cut_time = None
        self.thumbnail = thumbnail

    def on_cloud(self, msg):
        points = np.frombuffer(bytes(msg.data), np.float32).reshape(-1, msg.point_step // 4)
        left, right = points[points[:, 3] > 0, :2].copy(), points[points[:, 3] < 0, :2].copy()
        self.last_cloud = (msg.header, left, right)
        if self.cut_time is not None and to_seconds(msg.header.stamp) >= self.cut_time:
            self.memory.reset()
            self.last_time = self.cut_time = None
        self.process(*self.last_cloud)

    def process(self, header, left, right):
        now = to_seconds(header.stamp)
        dt = 0.1 if self.last_time is None else now - self.last_time
        if dt < 0 or dt > 1.0:
            self.memory.reset()
            dt = 0.1
        self.last_time = now
        motion = None
        if self.pose is not None and self.previous_pose is not None:
            (x0, y0, yaw0), (x1, y1, yaw1) = self.previous_pose, self.pose
            cos, sin = math.cos(yaw0), math.sin(yaw0)
            motion = (cos * (x1 - x0) + sin * (y1 - y0), -sin * (x1 - x0) + cos * (y1 - y0),
                      (yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi)
        self.previous_pose = self.pose
        self.memory.hold_time = self.hold_time if self.hold_time > 0 else (0.15 if self.pose is None else 0.5)
        left, right = self.memory.update(left, right, dt, motion)
        self.publish_cloud(header, left, right)
        if self.top_view_publisher.get_subscription_count():
            self.publish_top_view(header, left, right)
        if self.frame is not None and self.overlay_publisher.get_subscription_count():
            overlay = detection.draw_edges(np.ascontiguousarray(self.frame), left, right)
            self.publish_image(self.overlay_publisher, header, overlay)

    def publish_cloud(self, header, left, right):
        left, right = densify(left), densify(right)
        points = np.zeros((len(left) + len(right), 4), np.float32)
        points[:, :2] = np.vstack([left, right])
        points[:, 2] = 0.2
        points[:len(left), 3] = 1.0
        points[len(left):, 3] = -1.0
        cloud = PointCloud2()
        cloud.header = header
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = self.FIELDS
        cloud.point_step, cloud.row_step, cloud.is_dense = 16, 16 * len(points), True
        cloud.data = array.array("B", points.tobytes())
        self.cloud_publisher.publish(cloud)

    def publish_top_view(self, header, left, right):
        # 15 m ahead, 8 m to each side, car at the bottom
        canvas = np.zeros((480, 512, 3), np.uint8)
        for x in (5, 10, 15):
            cv2.line(canvas, (0, 479 - x * 31), (511, 479 - x * 31), (60, 60, 60), 1)
            cv2.putText(canvas, f"{x} m", (4, 475 - x * 31), 0, 0.5, (120, 120, 120), 1)
        cv2.rectangle(canvas, (244, 462), (268, 479), (255, 255, 255), -1)
        for line, colour in ((left, (0, 255, 255)), (right, (255, 0, 255))):
            for x, y in line:
                cv2.circle(canvas, (int(256 - y * 32), int(479 - x * 31)), 3, colour, -1)
        self.publish_image(self.top_view_publisher, header, canvas)

    def publish_image(self, publisher, header, image):
        msg = Image(header=header, height=image.shape[0], width=image.shape[1], encoding="bgr8", step=3 * image.shape[1])
        msg.data = array.array("B", image.tobytes())
        publisher.publish(msg)


if __name__ == "__main__":
    rclpy.init()
    rclpy.spin(LineMemoryNode())
