# The edge detector for the RC rover (donkey_ardu): camera 0.48 m above ground, pitched 15 degrees down.
# The image is warped to a level virtual camera and the detector runs in the scale of the full-size track.
import math
import sys
from pathlib import Path
import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import edge_detection as detection
from edge_detector_node import EdgeDetectorNode

SCALE = 10.6 / 1.2
PITCH = 0.2618            # rad, camera looks down
HEIGHT = 0.4775           # m above ground (donkey.urdf plus wheel radius)
FORWARD = 0.122           # m ahead of base_link


class RoverEdgeNode(EdgeDetectorNode):
    def __init__(self):
        detection.CAMERA_HEIGHT = HEIGHT * SCALE
        self.warp = None
        super().__init__()
        self.camera_forward_offset = FORWARD

    def on_camera_info(self, msg):
        super().on_camera_info(msg)
        if msg.k[0] > 0:
            k = np.array(msg.k).reshape(3, 3)
            c, s = math.cos(PITCH), math.sin(PITCH)
            rotation = np.array(((1, 0, 0), (0, c, s), (0, -s, c)))
            self.warp = k @ rotation @ np.linalg.inv(k)

    def on_image(self, msg):
        if self.warp is None or not (msg.width and msg.height) or msg.encoding not in ("bgr8", "rgb8"):
            return
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3).copy()
        level = cv2.warpPerspective(image, self.warp, (msg.width, msg.height))
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding=msg.encoding, step=3 * msg.width)
        out.data = level.tobytes()
        super().on_image(out)

    def publish_cloud(self, stamp, left, right):
        super().publish_cloud(stamp, left[::5] / SCALE, right[::5] / SCALE)


if __name__ == "__main__":
    rclpy.init()
    rclpy.spin(RoverEdgeNode())
