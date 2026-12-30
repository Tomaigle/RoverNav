"""
Stand-in for the OAK camera: plays a video in a loop on the topics of the real camera.

Publishes /oak/rgb/image_raw, /oak/rgb/camera_info and the tf base_link -> camera, so the
perception nodes run on a recording without changes. Example (full-size track):

python3 video_publisher.py test_straight.mp4 --camera-height 1.0
ros2 run rover_perception edge_detector --ros-args -p track_width:=10.6 -p ground_z:=0.0
"""

import argparse
import math
import sys

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

FRAME = "oak_rgb_camera_optical_frame"


def read_frames(path):
    # consecutive video frames in a loop, scaled down to 640 px width
    while True:
        video = cv2.VideoCapture(path)
        ok, frame = video.read()
        if not ok:
            sys.exit("cannot read video " + path)
        while ok:
            if frame.shape[1] > 640:
                size = (640, round(frame.shape[0] * 640 / frame.shape[1]))
                frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
            yield frame
            ok, frame = video.read()


class VideoPublisher(Node):
    def __init__(self, args):
        super().__init__("video_publisher")
        self.frames = read_frames(args.video)
        self.hfov = args.hfov
        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(
            Image, "/oak/rgb/image_raw", qos_profile_sensor_data
        )
        self.info_pub = self.create_publisher(
            CameraInfo, "/oak/rgb/camera_info", qos_profile_sensor_data
        )

        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = "base_link", FRAME
        tf.transform.translation.z = args.camera_height
        q = Rotation.from_euler("xyz", (-math.pi / 2, 0, -math.pi / 2)).as_quat()
        q = (Rotation.from_euler("y", args.pitch) * Rotation.from_quat(q)).as_quat()
        rotation = tf.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = (float(v) for v in q)
        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(tf)

        self.create_timer(1.0 / args.rate, self.publish_frame)

    def publish_frame(self):
        frame = next(self.frames)
        height, width = frame.shape[:2]
        msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = FRAME

        focal = width / 2 / math.tan(self.hfov / 2)
        info = CameraInfo(header=msg.header, width=width, height=height)
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [focal, 0.0, width / 2, 0.0, focal, height / 2, 0.0, 0.0, 1.0]
        self.info_pub.publish(info)
        self.image_pub.publish(msg)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="play a video as the OAK camera")
    parser.add_argument("video")
    parser.add_argument("--rate", type=float, default=10.0, help="frames per second")
    parser.add_argument("--hfov", type=float, default=1.66, help="[rad]")
    parser.add_argument("--camera-height", type=float, default=1.0, help="[m]")
    parser.add_argument("--pitch", type=float, default=0.0, help="[rad], positive down")
    rclpy.init()
    rclpy.spin(VideoPublisher(parser.parse_args()))
