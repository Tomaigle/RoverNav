# ROS 2 node: removes track edge points hidden behind a barrier and adds the barrier as an edge.
# lines (PointCloud2) + scan (LaserScan) + odom (optional) -> lines_filtered (PointCloud2), all in base_link.
import array
import math
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from closed_branch import ClosedBranchMonitor


class ClosedBranchNode(Node):
    def __init__(self):
        super().__init__("closed_branch_monitor")
        self.scan_x = self.declare_parameter("scan_forward_offset", 0.0).value   # lidar position ahead of base_link
        self.scan_yaw = self.declare_parameter("scan_yaw", 0.0).value            # lidar rotation, rad, left positive
        self.max_range = self.declare_parameter("max_range", 12.0).value
        self.monitor = ClosedBranchMonitor(keep_s=self.declare_parameter("keep_s", 4.0).value)
        self.last_odom = None
        self.publisher = self.create_publisher(PointCloud2, "lines_filtered", qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "lines", self.on_lines, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_odom is not None and 0 < now - self.last_odom < 0.5:
            dt = now - self.last_odom
            self.monitor.move(msg.twist.twist.linear.x * dt, msg.twist.twist.angular.z * dt)
        self.last_odom = now

    def on_scan(self, msg):
        ranges = np.asarray(msg.ranges, np.float32)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges)) + self.scan_yaw
        ok = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < min(msg.range_max, self.max_range))
        points = np.column_stack((ranges[ok] * np.cos(angles[ok]) + self.scan_x, ranges[ok] * np.sin(angles[ok])))
        self.monitor.observe(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, points[points[:, 0] > 0])

    def on_lines(self, msg):
        names = [f.name for f in msg.fields]
        data = point_cloud2.read_points(msg, field_names=["x", "y"] + (["side"] if "side" in names else []))
        xy = np.column_stack((data["x"], data["y"])).astype(np.float32)
        visible, barrier = self.monitor.filter(xy)
        side = np.zeros(len(xy), np.float32) if "side" not in names else np.asarray(data["side"], np.float32)
        kept = {(float(x), float(y)) for x, y in visible}
        side = side[[(float(x), float(y)) in kept for x, y in xy]]
        points = np.zeros((len(visible) + len(barrier), 4), np.float32)
        points[:, :2] = np.concatenate((visible, barrier))
        points[:, 2] = 0.2
        points[:len(visible), 3] = side                       # barrier points: side 0
        cloud = PointCloud2(header=msg.header, height=1, width=len(points), point_step=16,
                            row_step=16 * len(points), is_dense=True)
        cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate(("x", "y", "z", "side"))]
        cloud.data = array.array("B", points.tobytes())
        self.publisher.publish(cloud)


if __name__ == "__main__":
    rclpy.init()
    rclpy.spin(ClosedBranchNode())
