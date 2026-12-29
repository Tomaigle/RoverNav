# STOP sign from the camera: yellow board -> YOLOX-nano confirms "stop sign" -> orange stop line gives the distance.
# Publishes signs/detections (Detection3DArray, base_link), the same message as rover_perception/fake_sign_detector.
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from .rover_nodes import level_warp, run, to_array

SIZE, STOP_CLASS = 416, 11


class Yolox:
    def __init__(self, path, min_score):
        self.net, self.min_score = cv2.dnn.readNetFromONNX(path), min_score
        grid, stride = [], []
        for step in (8, 16, 32):
            n = SIZE // step
            x, y = np.meshgrid(np.arange(n), np.arange(n))
            grid.append(np.stack((x, y), 2).reshape(-1, 2))
            stride.append(np.full((n * n, 1), step))
        self.grid, self.stride = np.concatenate(grid), np.concatenate(stride)

    def stop_sign_score(self, bgr):
        self.net.setInput(bgr.transpose(2, 0, 1)[None].astype(np.float32))
        out = self.net.forward()[0]
        score = float((out[:, 4] * out[:, 5 + STOP_CLASS]).max())
        return score if score >= self.min_score else None


def find_sign(model, bgr, min_area):
    """Returns (score, column of the board centre) or None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (18, 150, 80), (35, 255, 255))
    n, _, stats, centres = cv2.connectedComponentsWithStats(mask)
    blobs = [k for k in range(1, n) if stats[k, 4] > min_area and 0.6 < stats[k, 2] / stats[k, 3] < 1.6]
    for k in sorted(blobs, key=lambda k: -stats[k, 4])[:2]:
        # the network is sensitive to how much of the crop the board fills, so a few crop sizes are tried
        for zoom in (3, 4, 6):
            side = int(max(24, zoom * stats[k, 2]))
            x0, y0 = int(max(0, centres[k][0] - side / 2)), int(max(0, centres[k][1] - side / 2))
            crop = cv2.resize(bgr[y0:y0 + side, x0:x0 + side], (SIZE, SIZE), interpolation=cv2.INTER_CUBIC)
            score = model.stop_sign_score(crop)
            if score is not None:
                return score, float(centres[k][0])
    return None


def orange_line(level, k, camera_height, lane_width):
    """Distance from the camera to the orange stop line, seen by a level camera."""
    fy, cy = k[1, 1], k[1, 2]
    first = int(cy) + 6
    hsv = cv2.cvtColor(level[first:], cv2.COLOR_BGR2HSV)
    mask = (hsv[:, :, 0] >= 6) & (hsv[:, :, 0] <= 24) & (hsv[:, :, 1] > 120) & (hsv[:, :, 2] > 70)
    count = mask.sum(1)
    distance = fy * camera_height / (np.arange(first, level.shape[0]) - cy)
    # the line crosses the whole lane, so its expected width in pixels depends on the distance
    rows = np.flatnonzero(count > np.maximum(40, 0.5 * lane_width * k[0, 0] / distance))
    return float(distance[rows[np.argmax(count[rows])]]) if len(rows) else None


class StopSignNode(Node):
    def __init__(self):
        super().__init__("stop_sign_detector")
        default = str(Path(get_package_share_directory("rover_track_edges")) / "models" / "yolox_nano.onnx")
        self.model = Yolox(self.declare_parameter("model", default).value,
                           self.declare_parameter("min_score", 0.45).value)
        self.pitch = self.declare_parameter("camera_pitch", 0.2618).value
        self.height = self.declare_parameter("camera_height_m", 0.4775).value
        self.forward = self.declare_parameter("camera_forward_offset", 0.122).value
        self.lane_width = self.declare_parameter("lane_width", 1.2).value
        self.min_area = self.declare_parameter("min_board_area", 20).value
        # lane_goal stops `stop_offset` before the reported point, so the point is shifted by this much from the line (negative: before it)
        self.past_line = self.declare_parameter("report_past_line", -0.4).value
        self.max_line = self.declare_parameter("max_line_distance", 2.5).value
        self.k, self.seen_at = None, None
        self.publisher = self.create_publisher(Detection3DArray, "signs/detections", 10)
        self.create_subscription(CameraInfo, "camera_info", self.on_camera_info, qos_profile_sensor_data)
        self.create_subscription(Image, "image", self.on_image, qos_profile_sensor_data)

    def on_camera_info(self, msg):
        if msg.k[0] > 0:
            self.k = np.array(msg.k).reshape(3, 3)

    def on_image(self, msg):
        if self.k is None or not (msg.width and msg.height) or msg.encoding not in ("bgr8", "rgb8"):
            return
        image = to_array(msg)
        bgr = image.copy() if msg.encoding == "bgr8" else image[:, :, ::-1].copy()
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        sign = find_sign(self.model, bgr, self.min_area)
        if sign:
            self.seen_at = now
        # the board leaves the image before the line does, so it is remembered for a few seconds
        if self.seen_at is None or not 0 <= now - self.seen_at < 4.0:
            return
        level = cv2.warpPerspective(bgr, level_warp(self.k, self.pitch), (msg.width, msg.height))
        line = orange_line(level, self.k, self.height, self.lane_width)
        if line is None or line > self.max_line:
            return
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = "stop_sign"
        hyp.hypothesis.score = sign[0] if sign else 0.5
        hyp.pose.pose.position.x = self.forward + line + self.past_line
        det = Detection3D()
        det.header.stamp, det.header.frame_id = msg.header.stamp, "base_link"
        det.results = [hyp]
        det.bbox.center = hyp.pose.pose
        out = Detection3DArray(header=det.header, detections=[det])
        self.publisher.publish(out)


def main():
    run(StopSignNode)
