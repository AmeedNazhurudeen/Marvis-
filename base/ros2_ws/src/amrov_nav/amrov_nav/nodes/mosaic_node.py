"""Stitches the downward camera into a live photo map as the vehicle moves. In: camera, /amrov/odom, /amrov/dvl (height above the
bottom), TF map->odom. Out: /amrov/mosaic/tile (JSON {i, j, size_m, png(base64)}) for each tile that changed."""
import base64
import json
import math
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from amrov_nav import frames
from amrov_nav.mosaic import TILE, Mosaic
from amrov_nav.nodes.util import jmsg, now_s, run


class MosaicNode(Node):
    def __init__(self):
        super().__init__("mosaic_node")
        p = lambda n, d: self.declare_parameter(n, d).value
        topic = p("camera_topic", "/amrov/camera/down/compressed")
        self.pitch = math.radians(p("pitch_deg", 90.0))          # 90 = looking straight down. CHECK on the real vehicle
        self.hfov = math.radians(p("camera_hfov_deg", 80.0))     # in water
        self.cam_fwd, self.cam_down, self.dvl_down = p("camera_forward_m", 0.18), p("camera_down_m", 0.2), p("dvl_down_m", 0.195)
        self.enhance = p("enhance", False)                       # real water: restore colour and contrast
        self.map = Mosaic(p("metres_per_pixel", 0.02))
        self.odom, self.odom_t, self.alt, self.alt_t, self.last = None, 0.0, 0.0, 0.0, None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, "/amrov/odom", self.on_odom, 20)
        self.create_subscription(String, "/amrov/dvl", self.on_dvl, 10)
        self.create_subscription(CompressedImage, topic, self.on_image, 1)
        self.create_subscription(String, "/amrov/ui_cmd", self.on_ui, 10)
        latched = QoSProfile(depth=400, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, "/amrov/mosaic/tile", latched)
        self.create_timer(1.0, self.publish)

    def on_odom(self, o):
        self.odom, self.odom_t = o, now_s(self)

    def on_dvl(self, m):
        d = json.loads(m.data)
        if d.get("valid") and d.get("altitude", -1) > 0:
            self.alt, self.alt_t = d["altitude"], now_s(self)

    def on_ui(self, m):
        if json.loads(m.data).get("action") == "clear_map":
            self.map.clear()
            self.last = None

    def on_image(self, msg):
        now = now_s(self)
        if self.odom is None or now - self.odom_t > 0.5 or now - self.alt_t > 1.5:
            return
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        x, y, yaw = p.x, p.y, frames.yaw_from_quat(q.x, q.y, q.z, q.w)
        if not (math.isfinite(x + y + p.z) and -100.0 < p.z < 1.0):
            return
        try:
            t = self.tf.lookup_transform("map", "odom", Time()).transform
            a = frames.yaw_from_quat(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
            x, y = t.translation.x + math.cos(a) * x - math.sin(a) * y, t.translation.y + math.sin(a) * x + math.cos(a) * y
            yaw = frames.wrap(yaw + a)
        except TransformException:
            pass
        floor = p.z - self.dvl_down - self.alt
        camera = (x + self.cam_fwd * math.cos(yaw), y + self.cam_fwd * math.sin(yaw), p.z - self.cam_down)
        if not 0.4 < camera[2] - floor < 6.0:                     # too close to focus, or too far to see through water
            return
        moved = self.last is None or math.hypot(x - self.last[0], y - self.last[1]) > 0.25 or abs(frames.wrap(yaw - self.last[2])) > 0.2 \
            or abs(p.z - self.last[3]) > 0.25
        if not moved:
            return
        import cv2
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        if self.enhance:
            img = np.clip(img * (img.mean() / np.maximum(img.reshape(-1, 3).mean(axis=0), 1.0)), 0, 255).astype(np.uint8)   # gray-world white balance
            lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
            lab[:, :, 0] = cv2.createCLAHE(2.0, (8, 8)).apply(lab[:, :, 0])
            img = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
        if self.map.add(img, self.hfov, camera, yaw, self.pitch, floor):
            self.last = (x, y, yaw, p.z)

    def publish(self):
        for key in list(self.map.dirty):
            self.pub.publish(jmsg(dict(i=key[0], j=key[1], size_m=TILE * self.map.res, png=base64.b64encode(self.map.png(key)).decode())))
        self.map.dirty.clear()


def main():
    run(MosaicNode)
