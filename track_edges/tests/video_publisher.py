# Fake camera: publishes frames of a video file on /image_raw at a steady rate, in a loop.
# Usage: python3 tests/video_publisher.py video.mp4 [frames_per_second]
import array
import sys
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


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
    def __init__(self, frames, rate):
        super().__init__("video_publisher")
        self.frames = frames
        self.publisher = self.create_publisher(Image, "image_raw", 5)
        self.create_timer(1.0 / rate, self.publish_frame)

    def publish_frame(self):
        frame = next(self.frames)
        height, width = frame.shape[:2]
        data = array.array("B")
        data.frombytes(frame.tobytes())
        msg = Image(height=height, width=width, encoding="bgr8", step=3 * width)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.data = data
        self.publisher.publish(msg)


if __name__ == "__main__":
    rate = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
    print(f"publishing {sys.argv[1]} on /image_raw at {rate} fps")
    rclpy.init()
    rclpy.spin(VideoPublisher(read_frames(sys.argv[1]), rate))
