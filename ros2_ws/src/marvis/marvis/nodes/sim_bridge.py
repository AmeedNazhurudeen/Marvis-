"""SIMULATION ONLY. AMROV's stand-in for the vehicle hardware, plus MARVIS's second bottom camera and dimmable lights.
The lights follow ArduSub's output 9, as the real lamps would: screen slider -> guidance -> ArduSub -> output 9."""
import json
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from amrov_nav.nodes import uuv_bridge
from amrov_nav.nodes.util import run

LIGHT_SERVO = 9


class SimBridge(uuv_bridge.UuvBridge):
    def __init__(self):
        self.light = 0.0                       # 0..1
        super().__init__()
        self.p_right = self.create_publisher(CompressedImage, "/marvis/camera/down_right/compressed", 2)
        self.create_subscription(Image, "/bluerov2/down_right/image_raw", lambda m: self.on_image(m, self.p_right, "down_right"), qos_profile_sensor_data)
        self.create_subscription(String, "/amrov/vehicle", self.on_vehicle, 10)

    def on_vehicle(self, m):
        pwm = json.loads(m.data).get("aux", {}).get(str(LIGHT_SERVO), 0)
        self.light = max(0.0, min(1.0, (pwm - 1100) / 800.0)) if pwm > 800 else 0.0

    def on_image(self, im, pub=None, frame="camera_link"):
        if frame != "camera_link" and self.light > 0.0:            # lamps brighten what the bottom cameras see
            img = np.frombuffer(bytes(im.data), np.uint8).astype(np.float32) * (1.0 + 0.35 * self.light)
            im.data = np.clip(img, 0, 255).astype(np.uint8).tobytes()
        super().on_image(im, pub, frame)


def main():
    run(SimBridge)
