"""Parts shared by the perception nodes: camera input, fixed transforms, edge point clouds."""

import array

import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener  # pyright: ignore

from rover_perception.track_edges.level_camera import LevelCamera

FULL_TRACK_WIDTH = 10.6  # [m] the edge logic is tuned in metres of the full-size track
LATEST_IMAGE = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
CLOUD_FIELDS = [
    PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
    for i, name in enumerate(("x", "y", "z", "side"))
]


def to_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def declare_scale(node):
    """Return the ratio of the full-size track to the track the rover drives on."""
    return FULL_TRACK_WIDTH / node.declare_parameter("track_width", 1.2).value


def make_cloud(header, points, side):
    """Pack (N, 2) points in base_link; side: 1 left edge, -1 right edge, 0 barrier."""
    data = np.zeros((len(points), 4), np.float32)
    data[:, :2] = points
    data[:, 2] = 0.2
    data[:, 3] = side
    cloud = PointCloud2(header=header, height=1, width=len(data), fields=CLOUD_FIELDS)
    cloud.header.frame_id = "base_link"
    cloud.point_step, cloud.row_step, cloud.is_dense = 16, 16 * len(data), True
    cloud.data = array.array("B", data.tobytes())
    return cloud


def read_cloud(msg):
    """Return (N, 2) points and their side, from a cloud written by make_cloud."""
    data = np.frombuffer(bytes(msg.data), np.float32).reshape(-1, 4)
    return data[:, :2].copy(), data[:, 3].copy()


class FixedTransforms:
    """Transforms of sensors mounted on the rover, looked up in tf once."""

    def __init__(self, node):
        self.node, self.known = node, {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def to_base(self, frame):
        """Return (3x3 rotation, position) of the frame in base_link, or None if tf has none yet."""
        if frame not in self.known:
            try:
                tf = self.buffer.lookup_transform("base_link", frame, Time()).transform
            except TransformException as e:
                self.node.get_logger().warn(str(e), throttle_duration_sec=2.0)
                return None
            q, p = tf.rotation, tf.translation
            rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            self.known[frame] = rotation, np.array([p.x, p.y, p.z])
        return self.known[frame]


class CameraNode(Node):
    """Node that receives every colour image together with the matching LevelCamera."""

    def __init__(self, name):
        super().__init__(name)
        self.ground_z = self.declare_parameter("ground_z", -0.0365).value
        self.bridge = CvBridge()
        self.transforms = FixedTransforms(self)
        self.info = None
        self.camera = None
        self.create_subscription(
            CameraInfo, "/oak/rgb/camera_info", self.on_info, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/oak/rgb/image_raw", self.on_image, LATEST_IMAGE
        )

    def on_info(self, msg):
        if msg.k[0] <= 0:  # an uncalibrated camera sends zeros
            return
        if (
            self.info is None
            or list(msg.k) != list(self.info.k)
            or list(msg.d) != list(self.info.d)
        ):
            self.info, self.camera = msg, None

    def on_image(self, msg):
        if self.info is None:
            self.get_logger().warn("no camera_info yet", throttle_duration_sec=5.0)
            return
        if self.camera is None or self.camera_size != (msg.width, msg.height):
            pose = self.transforms.to_base(msg.header.frame_id)
            if pose is None:
                return
            self.camera = LevelCamera(
                msg.width,
                msg.height,
                np.array(self.info.k).reshape(3, 3),
                np.array(self.info.d),
                *pose,
                self.ground_z,
            )
            self.camera_size = (msg.width, msg.height)
        self.on_frame(msg.header, self.bridge.imgmsg_to_cv2(msg, "bgr8"), self.camera)

    def on_frame(self, header, bgr, camera):
        raise NotImplementedError
