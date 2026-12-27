# ROS 2 node: camera image -> point cloud of the track edges for Nav2 (and any other subscriber).
import array
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
import edge_detection as detection
import geometry
from point_densify import densify


class EdgeDetectorNode(Node):
    def __init__(self):
        super().__init__("edge_detector")
        self.frame_id = self.declare_parameter("frame_id", "base_link").value
        self.camera_forward_offset = self.declare_parameter("camera_forward_offset", 0.0).value
        detection.CAMERA_HEIGHT = self.declare_parameter("camera_height", detection.CAMERA_HEIGHT).value
        self.sides_from_centreline = self.declare_parameter("sides_from_centreline", True).value
        self.side_guard = geometry.SideGuard() if self.declare_parameter("side_guard", True).value else None
        self.last_time = None
        self.cloud_publisher = self.create_publisher(PointCloud2, "track_edges", qos_profile_sensor_data)
        self.preview_publisher = self.create_publisher(Image, "track_edges_image", 10)
        self.create_subscription(CameraInfo, "camera_info", self.on_camera_info, qos_profile_sensor_data)
        self.create_subscription(Image, "image", self.on_image, qos_profile_sensor_data)

    def on_camera_info(self, msg):
        if msg.k[0] > 0:  # an uncalibrated camera sends zeros
            detection.HFOV = 2 * math.atan(msg.width / 2 / msg.k[0])

    def on_image(self, msg):
        if not (msg.width and msg.height):
            return
        if msg.encoding not in ("bgr8", "rgb8"):
            self.get_logger().error("unsupported encoding " + msg.encoding, once=True)
            return
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        bgr = image if msg.encoding == "bgr8" else image[:, :, ::-1].copy()
        left, right = detection.detect_edges(bgr, sides_from_centreline=self.sides_from_centreline)
        if self.side_guard:
            # after a break in the video (or when time goes back) the old sides no longer apply
            now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.last_time is None or not 0 <= now - self.last_time < 0.5:
                self.side_guard.reset()
            self.last_time = now
            left, right = self.side_guard.update(left, right)
        if self.preview_publisher.get_subscription_count():
            self.publish_preview(msg.header, detection.draw_edges(bgr, left, right))
        self.publish_cloud(msg.header.stamp, densify(left), densify(right))

    def publish_cloud(self, stamp, left, right):
        points = np.zeros((len(left) + len(right), 4), np.float32)
        points[:, :2] = np.vstack([left, right])
        points[:, 0] += self.camera_forward_offset
        points[:, 2] = 0.2
        points[:len(left), 3] = 1.0
        points[len(left):, 3] = -1.0
        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = stamp, self.frame_id
        cloud.height, cloud.width = 1, len(points)
        cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(("x", "y", "z", "side"))]
        cloud.point_step, cloud.row_step, cloud.is_dense = 16, 16 * len(points), True
        cloud.data = array.array("B", points.tobytes())
        self.cloud_publisher.publish(cloud)

    def publish_preview(self, header, image):
        msg = Image(header=header, height=image.shape[0], width=image.shape[1], encoding="bgr8", step=3 * image.shape[1])
        msg.data = array.array("B", image.tobytes())
        self.preview_publisher.publish(msg)


if __name__ == "__main__":
    rclpy.init()
    rclpy.spin(EdgeDetectorNode())
