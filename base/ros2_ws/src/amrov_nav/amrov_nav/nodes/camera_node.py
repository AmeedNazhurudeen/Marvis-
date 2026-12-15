"""Camera driver for the REAL vehicle. `source`: /dev/video0, or an RTSP address from BlueOS' camera manager, e.g.
rtsp://192.168.2.2:8554/video_udp_stream_0 (copy the exact address BlueOS shows). Publishes JPEG on /amrov/camera/compressed."""
import threading
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from amrov_nav.nodes.util import header, run


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera_node")
        self.source = self.declare_parameter("source", "/dev/video0").value
        self.pub = self.create_publisher(CompressedImage, self.declare_parameter("topic", "/amrov/camera/compressed").value, 2)
        if self.source:                                          # empty: this camera is not fitted
            threading.Thread(target=self.loop, daemon=True).start()

    def loop(self):
        import cv2
        while rclpy.ok():
            cap = cv2.VideoCapture(int(self.source) if self.source.isdigit() else self.source)
            last = 0.0
            while rclpy.ok() and cap.isOpened():
                ok, frame = cap.read()
                if not ok:
                    break
                if time.time() - last >= 0.1:
                    last = time.time()
                    ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                    if ok and rclpy.ok():
                        m = CompressedImage()
                        m.header, m.format, m.data = header(self, "camera_link"), "jpeg", jpg.tobytes()
                        self.pub.publish(m)
            cap.release()
            self.get_logger().warn(f"camera {self.source} not available, retrying", throttle_duration_sec=10.0)
            time.sleep(2.0)


def main():
    run(CameraNode)
