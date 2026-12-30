"""STOP sign from the camera -> signs/detections, the same message as fake_sign_detector."""

from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.utilities import try_shutdown
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from rover_perception.node_tools import CameraNode, to_seconds
from rover_perception.track_edges.stop_sign import StopLineFinder, Yolox


class StopSignDetector(CameraNode):
    def __init__(self):
        super().__init__("stop_sign_detector")
        model = (
            Path(get_package_share_directory("rover_perception"))
            / "models"
            / "yolox_nano.onnx"
        )
        self.track_width = self.declare_parameter("track_width", 1.2).value
        # lane_goal starts braking mission.stop_offset before the reported point, which is this far from the line
        self.line_offset = self.declare_parameter("line_offset", -0.4).value
        self.finder = StopLineFinder(
            Yolox(str(model), self.declare_parameter("min_score", 0.45).value),
            min_area=self.declare_parameter("min_board_area", 20).value,
            max_distance=self.declare_parameter("max_line_distance", 2.5).value,
        )
        self.pub = self.create_publisher(Detection3DArray, "signs/detections", 10)

    def on_frame(self, header, bgr, camera):
        found = self.finder.update(
            to_seconds(header.stamp), bgr, camera, self.track_width
        )
        if found is None:
            return
        distance, score = found

        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = "stop_sign"
        hyp.hypothesis.score = score
        hyp.pose.pose.position.x = camera.forward + distance + self.line_offset

        det = Detection3D()
        det.header.stamp = header.stamp
        det.header.frame_id = "base_link"
        det.results = [hyp]
        det.bbox.center = hyp.pose.pose
        self.pub.publish(Detection3DArray(header=det.header, detections=[det]))


def main():
    rclpy.init()
    node = StopSignDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try_shutdown()


if __name__ == "__main__":
    main()
