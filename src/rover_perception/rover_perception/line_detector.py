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
from tf2_ros import Buffer, TransformException, TransformListener  # pyright: ignore


# TODO: change this to more robust model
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

        self.info = None
        self.extrinsic = None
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

    def camera_pose(self, frame):
        if self.extrinsic is None:
            try:
                tf = self.tfBuffer.lookup_transform(
                    "base_link", frame, Time()
                ).transform
            except TransformException as e:
                self.get_logger().warn(str(e), throttle_duration_sec=2.0)
                return None
            q, p = tf.rotation, tf.translation
            self.extrinsic = (
                Rotation.from_quat([q.x, q.y, q.z, q.w]),
                np.array([p.x, p.y, p.z]),
            )
        return self.extrinsic

    def on_image(self, msg):
        if self.info is None:
            return

        bgr8 = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        mask = whiteMask(bgr8, self.s_max, self.v_min)
        out = self.bridge.cv2_to_imgmsg(mask, "mono8")
        out.header = msg.header
        self.mask_pub.publish(out)

        pose = self.camera_pose(msg.header.frame_id)
        if pose is None:
            return
        rotation, camera_pos = pose

        rows, cols = np.nonzero(mask)
        pixels = np.column_stack((cols, rows))  # (u, v)

        k = np.array(self.info.k).reshape(3, 3)
        d = np.array(self.info.d)

        rays = pixels_to_rays(pixels, k, d)
        rays_base = rotation.apply(rays)

        # hit the ground: camera_pos + t * ray has z == ground_z
        rays_base = rays_base[rays_base[:, 2] < -1e-3]  # only rays going down
        t = (self.ground_z - camera_pos[2]) / rays_base[:, 2]
        points = camera_pos + rays_base * t[:, None]

        # keep only points in range
        x = points[:, 0]
        keep = (x > self.min_x) & (x < self.max_x)
        points = points[keep]

        # one point per grid cell
        cells = np.floor(points[:, :2] / self.cell)
        _, first = np.unique(cells, axis=0, return_index=True)
        points = points[first]

        header = Header(stamp=msg.header.stamp, frame_id="base_link")
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))


def main():
    rclpy.init()
    rclpy.spin(LineDetector())


if __name__ == "__main__":
    main()
