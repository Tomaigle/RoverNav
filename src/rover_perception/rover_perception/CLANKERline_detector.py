#!/usr/bin/env python3
"""White track lines from the RGB camera -> PointCloud2 on the ground, in base_link."""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


def white_mask(bgr, s_max, v_min):
    """Step 1: which pixels are line. Swap this out for YOLO later."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, (0, 0, v_min), (180, s_max, 255))


def quat_to_matrix(x, y, z, w):
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def project_to_ground(pixels, k, d, rot, origin, ground_z):
    """Step 2: (N, 2) pixels -> (M, 3) points on the plane z = ground_z in base_link."""
    if len(pixels) == 0:
        return np.empty((0, 3))
    # ray through each pixel, in the optical frame (x right, y down, z forward)
    norm = cv2.undistortPoints(pixels.reshape(-1, 1, 2).astype(np.float64), k, d)
    rays = np.column_stack((norm.reshape(-1, 2), np.ones(len(pixels))))
    rays = rays @ rot.T  # same rays, in base_link axes
    rays = rays[rays[:, 2] < -1e-3]  # keep only rays that go down
    t = (ground_z - origin[2]) / rays[:, 2]  # origin + t * ray hits the ground
    return origin + rays * t[:, None]


class LineDetector(Node):
    def __init__(self):
        super().__init__("line_detector")
        self.s_max = self.declare_parameter("s_max", 60).value
        self.v_min = self.declare_parameter("v_min", 180).value
        self.ground_z = self.declare_parameter("ground_z", 0.0).value
        self.min_x = self.declare_parameter("min_x", 0.3).value
        self.max_x = self.declare_parameter("max_x", 4.0).value
        self.cell = self.declare_parameter("cell", 0.03).value

        self.bridge = CvBridge()
        self.info = None
        self.extrinsic = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

        self.cloud_pub = self.create_publisher(PointCloud2, "/lines/points", 5)
        self.mask_pub = self.create_publisher(Image, "/lines/mask", 5)
        self.create_subscription(
            CameraInfo, "/oak/rgb/camera_info", self.on_info, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/oak/rgb/image_raw", self.on_image, qos_profile_sensor_data
        )

    def on_info(self, msg):
        self.info = msg

    def camera_pose(self, frame):
        """base_link <- camera. The mount is fixed, so look it up once."""
        if self.extrinsic is None:
            try:
                t = self.tf.lookup_transform("base_link", frame, Time()).transform
            except TransformException as e:
                self.get_logger().warn(str(e), throttle_duration_sec=2.0)
                return None
            q, p = t.rotation, t.translation
            self.extrinsic = (
                quat_to_matrix(q.x, q.y, q.z, q.w),
                np.array([p.x, p.y, p.z]),
            )
        return self.extrinsic

    def on_image(self, msg):
        if self.info is None:
            return
        pose = self.camera_pose(msg.header.frame_id)
        if pose is None:
            return

        mask = white_mask(
            self.bridge.imgmsg_to_cv2(msg, "bgr8"), self.s_max, self.v_min
        )
        debug = self.bridge.cv2_to_imgmsg(mask, "mono8")
        debug.header = msg.header
        self.mask_pub.publish(debug)

        rows, cols = np.nonzero(mask)
        k = np.array(self.info.k).reshape(3, 3)
        pts = project_to_ground(
            np.column_stack((cols, rows)),
            k,
            np.array(self.info.d),
            *pose,
            self.ground_z,
        )
        keep = (pts[:, 0] > self.min_x) & (pts[:, 0] < self.max_x)
        pts = pts[keep]
        # one point per cell, so near lines don't flood the costmap
        _, first = np.unique(
            np.floor(pts[:, :2] / self.cell), axis=0, return_index=True
        )
        pts = pts[first]

        header = Header(stamp=msg.header.stamp, frame_id="base_link")
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, pts))


def main():
    rclpy.init()
    rclpy.spin(LineDetector())


if __name__ == "__main__":
    main()
