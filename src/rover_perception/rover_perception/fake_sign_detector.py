import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.utilities import try_shutdown
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

SIGNS = [(5.0, -1.0), (11.0, 9.0)]


def visible_pos(rov_x, rov_y, yaw, sign, max_range, hfov):
    dx = sign[0] - rov_x
    dy = sign[1] - rov_y

    c, s = math.cos(-yaw), math.sin(-yaw)
    x = c * dx - s * dy
    y = s * dx + c * dy

    if x <= 0.0:
        return None

    dist = math.hypot(x, y)
    if dist > max_range:
        return None

    angle = abs(math.atan2(y, x))
    if angle > hfov * 0.5:
        return None

    return (x, y)


class FakeSignDetector(Node):
    def __init__(self):
        super().__init__("fake_sign_detector")
        self.max_range = 6.0
        self.hfov = math.radians(70)
        self.pub = self.create_publisher(Detection3DArray, "signs/detections", 10)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_odom, 10)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        out = Detection3DArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "base_link"

        detections = []
        for sign in SIGNS:
            rel = visible_pos(p.x, p.y, yaw, sign, self.max_range, self.hfov)
            if rel is None:
                continue

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = "stop_sign"
            hyp.hypothesis.score = 1.0
            hyp.pose.pose.position.x, hyp.pose.pose.position.y = rel

            det = Detection3D()
            det.header.stamp = out.header.stamp
            det.header.frame_id = out.header.frame_id
            det.results = [hyp]
            det.bbox.center.position.x = hyp.pose.pose.position.x
            det.bbox.center.position.y = hyp.pose.pose.position.y
            det.bbox.center.position.z = hyp.pose.pose.position.z
            det.bbox.center.orientation = hyp.pose.pose.orientation

            detections.append(det)

        out.detections = detections
        self.pub.publish(out)


def main():
    rclpy.init()
    node = FakeSignDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
