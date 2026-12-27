import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


def whiteMask(bgr, s_max, v_min):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lower_white = np.array([0, 0, v_min])
    upper_white = np.array([180, s_max, 255])
    return cv2.inRange(hsv, lower_white, upper_white)


def pixels_to_rays(pixels, k, d):
    if len(pixels) == 0:
        return np.empty((0, 3))
    points = pixels.reshape(-1, 1, 2).astype(np.float64)
    norm = cv2.undistortPoints(points, k, d)
    xy = norm.reshape(-1, 2)
    return np.column_stack((xy, np.ones(len(pixels))))


class LineDetector(Node):
    def __init__(self) -> None:
        super().__init__("LaneDetector")

        self.s_max = self.declare_parameter("s_max", 60).value
        self.v_min = self.declare_parameter("v_min", 180).value
        self.min_x = self.declare_parameter("min_x", 0.3).value
        self.max_x = self.declare_parameter("max_x", 4.0).value
        self.cell = self.declare_parameter("cell", 0.03).value
        self.ground_z = self.declare_parameter("ground_z", 0.0).value
        self.extrinsic = None

        self.info = None
        self.bridge = CvBridge()

        self.tfBuffer = Buffer()
        self.tfListener = TransformListener(self.tfBuffer, self)

        self.create_subscription(
            CameraInfo, "/oak/rgb/camera_info", self.on_info, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/oak/rgb/image_raw", self.on_image, qos_profile_sensor_data
        )

        self.mask_pub = self.create_publisher(Image, "lines/mask", 5)
        self.cloud_pub = self.create_publisher(PointCloud2, "lines/points", 5)

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        if self.info is None:
            return

        bgr8 = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        mask = whiteMask(bgr8, self.s_max, self.v_min)
        out = self.bridge.cv2_to_imgmsg(mask, "mono8")
        out.header = msg.header

        self.mask_pub.publish(out)

        rows, cols = np.nonzero(mask)
        pixels = np.column_stack((cols, rows))

        k = np.array(self.info.k).reshape(3, 3)
        d = np.array(self.info.d)

        try:
            tf = self.tfBuffer.lookup_transform(
                "base_link", msg.header.frame_id, Time()
            ).transform
        except TransformException as e:
            self.get_logger().warn(str(e), throttle_duration_sec=2.0)
            return
        q = tf.rotation
        p = tf.translation

        rays = pixels_to_rays(pixels, k, d)

        rays_base = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(rays)

        camera_pos = np.array([p.x, p.y, p.z])

        # filtering the points with some llm black magic bcs I am too stupid for it
        rays_base = rays_base[rays_base[:, 2] < -1e-3]  # only rays going down
        t = -camera_pos[2] / rays_base[:, 2]  # how far to stretch each ray
        points = camera_pos + rays_base * t[:, None]  # where it hits the ground

        # only points that are 0.3 - 4.0m
        x = points[:, 0]
        keep = (x > 0.3) & (x < 4.0)
        points = points[keep]

        _, first = np.unique(np.floor(points[:, :2] / 0.03), axis=0, return_index=True)
        points = points[first]

        header = Header(stamp=msg.header.stamp, frame_id="base_link")
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))


def main():
    rclpy.init()
    rclpy.spin(LineDetector())


if __name__ == "__main__":
    main()
