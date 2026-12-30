"""Camera image -> left and right track edge of this frame (lines/raw)."""

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import try_shutdown
from sensor_msgs.msg import Image, PointCloud2

from rover_perception.node_tools import (
    CameraNode,
    declare_scale,
    make_cloud,
    to_seconds,
)
from rover_perception.track_edges import edge_detection, geometry
from rover_perception.track_edges.point_densify import densify


class EdgeDetector(CameraNode):
    def __init__(self):
        super().__init__("edge_detector")
        self.scale = declare_scale(self)
        self.sides_from_centreline = self.declare_parameter(
            "sides_from_centreline", True
        ).value
        self.side_guard = (
            geometry.SideGuard()
            if self.declare_parameter("side_guard", True).value
            else None
        )
        self.last_time = None
        self.cloud_pub = self.create_publisher(
            PointCloud2, "lines/raw", qos_profile_sensor_data
        )
        self.image_pub = self.create_publisher(Image, "lines/image", 5)

    def on_frame(self, header, bgr, camera):
        edge_detection.HFOV = camera.hfov
        edge_detection.CAMERA_HEIGHT = camera.height * self.scale
        level = camera.level(bgr)
        left, right = edge_detection.detect_edges(
            level, sides_from_centreline=self.sides_from_centreline
        )

        if self.side_guard:
            # after a break in the images (or when time goes back) the old sides no longer apply
            now = to_seconds(header.stamp)
            if self.last_time is None or not 0 <= now - self.last_time < 0.5:
                self.side_guard.reset()
            self.last_time = now
            left, right = self.side_guard.update(left, right)

        if self.image_pub.get_subscription_count():
            preview = edge_detection.draw_edges(level, left, right)
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(preview, "bgr8", header))

        left, right = densify(left, step=0.5), densify(right, step=0.5)
        points = np.vstack((left, right)) / self.scale + (camera.forward, camera.left)
        side = np.repeat((1.0, -1.0), (len(left), len(right)))
        self.cloud_pub.publish(make_cloud(header, points, side))


def main():
    rclpy.init()
    node = EdgeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
