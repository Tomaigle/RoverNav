from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

import cv2
import numpy as np


def whiteMask(bgr, s_max, v_min):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lower_white = np.array([0, 0, v_min])
    upper_white = np.array([180, s_max, 255])
    return cv2.inRange(hsv, lower_white, upper_white)


class LineDetector(Node):
    def __init__(self) -> None:
        super().__init__("LaneDetector")

        self.s_max = self.declare_parameter("s_max", 60).value
        self.v_min = self.declare_parameter("v_min", 180).value

        self.info = None
        self.bridge = CvBridge()

        self.create_subscription(
            CameraInfo, "/oak/rgb/camera_info", self.on_info, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/oak/rgb/image_raw", self.on_image, qos_profile_sensor_data
        )

        self.mask_pub = self.create_publisher(Image, "lines/mask", 5)

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        bgr8 = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        mask = whiteMask(bgr8, self.s_max, self.v_min)
        out = self.bridge.cv2_to_imgmsg(mask, "mono8")
        out.header = msg.header
        self.mask_pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(LineDetector())


if __name__ == "__main__":
    main()
