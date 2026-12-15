"""Builds the 3D map from every sensor and publishes it on /amrov/map3d (JSON, about once a second when it changes).
In: /amrov/odom (position + depth), /amrov/sonar/beam, /amrov/dvl, /amrov/camera/compressed, TF map->odom (SLAM correction)."""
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
from amrov_msgs.msg import SonarBeam
from amrov_nav import frames, sonar
from amrov_nav.map3d import VoxelMap
from amrov_nav.nodes.util import jmsg, now_s, run


class Map3dNode(Node):
    def __init__(self):
        super().__init__("map3d_node")
        p = lambda n, d: self.declare_parameter(n, d).value
        # where the sensors sit, metres from the vehicle centre. CHECK on the real vehicle
        self.sonar_fwd, self.sonar_up = p("sonar_forward_m", 0.15), p("sonar_up_m", 0.148)
        self.dvl_fwd, self.dvl_down = p("dvl_forward_m", -0.126), p("dvl_down_m", 0.195)
        self.cam_fwd, self.cam_down = p("camera_forward_m", 0.23), p("camera_down_m", 0.067)
        self.hfov = math.radians(p("camera_hfov_deg", 80.0))
        self.map = VoxelMap(p("cell_m", 0.1))
        self.odom, self.odom_t, self.cam_t = None, 0.0, 0.0
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Odometry, "/amrov/odom", self.on_odom, 20)
        self.create_subscription(SonarBeam, "/amrov/sonar/beam", self.on_beam, 100)
        self.create_subscription(String, "/amrov/dvl", self.on_dvl, 10)
        self.create_subscription(CompressedImage, "/amrov/camera/compressed", self.on_image, 1)
        self.create_subscription(String, "/amrov/ui_cmd", self.on_ui, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, "/amrov/map3d", latched)
        self.create_timer(1.0, self.publish)

    def on_odom(self, o):
        self.odom, self.odom_t = o, now_s(self)

    def pose(self):
        """(x, y, z, yaw) in the map frame, or None without a fresh, believable position"""
        if self.odom is None or now_s(self) - self.odom_t > 1.0:
            return None
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        x, y, yaw = p.x, p.y, frames.yaw_from_quat(q.x, q.y, q.z, q.w)
        if not (math.isfinite(x + y + p.z) and -100.0 < p.z < 3.0):
            return None
        try:
            t = self.tf.lookup_transform("map", "odom", Time()).transform
            a = frames.yaw_from_quat(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
            x, y = t.translation.x + math.cos(a) * x - math.sin(a) * y, t.translation.y + math.sin(a) * x + math.cos(a) * y
            yaw = frames.wrap(yaw + a)
        except TransformException:
            pass
        return x, y, p.z, yaw

    def on_beam(self, b):
        pose = self.pose()
        if pose is None:
            return
        at = (pose[0], pose[1], pose[3])
        origin = sonar.hit_world(at, (self.sonar_fwd, 0.0), 0.0, 0.0)
        hit = sonar.hit_world(at, (self.sonar_fwd, 0.0), b.bearing, b.range) if b.range > 0 else None
        self.map.add_beam(origin, min(pose[2] + self.sonar_up, -0.01), hit)

    def on_dvl(self, m):
        d, pose = json.loads(m.data), self.pose()
        if pose is None or not d.get("valid") or d.get("altitude", -1) <= 0:
            return
        self.map.add_floor(pose[0] + self.dvl_fwd * math.cos(pose[3]), pose[1] + self.dvl_fwd * math.sin(pose[3]), pose[2] - self.dvl_down - d["altitude"])

    def on_image(self, m):
        pose = self.pose()
        if pose is None or now_s(self) - self.cam_t < 1.0:
            return
        self.cam_t = now_s(self)
        import cv2
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        eye = (pose[0] + self.cam_fwd * math.cos(pose[3]), pose[1] + self.cam_fwd * math.sin(pose[3]), pose[2] - self.cam_down)
        self.map.colour(eye, pose[3], img[:, :, ::-1], self.hfov)

    def on_ui(self, m):
        if json.loads(m.data).get("action") == "clear_map":
            self.map.clear()

    def publish(self):
        if self.map.changed:
            self.map.changed = False
            self.pub.publish(jmsg(self.map.to_dict()))


def main():
    run(Map3dNode)
