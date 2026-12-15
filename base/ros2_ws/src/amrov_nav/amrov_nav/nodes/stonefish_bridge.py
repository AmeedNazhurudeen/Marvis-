"""SIMULATION ONLY (Stonefish). Connects Stonefish (physics + sensors) to the AMROV stack:
  ArduSub SITL --servo PWM--> thrusters          (ArduPilot's JSON simulator interface, UDP 9002)
  Stonefish IMU + pose --> ArduSub SITL
  Stonefish DVL --> Water Linked protocol server (so the real dvl_node driver is used)
  Stonefish scanning sonar --> /amrov/sonar/beam (replaces ping360_node: Stonefish turns its own sonar head)
  Stonefish camera --> /amrov/camera/compressed ; Stonefish pose --> /amrov/sim/truth"""
import json
import math
import os
import random
import socket
import struct
import threading
import time
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from std_msgs.msg import Float64MultiArray, String
from stonefish_ros2.msg import DVL
from amrov_msgs.msg import SonarBeam
from amrov_nav import frames, sonar
from amrov_nav.nodes.sim_devices import SimDevices
from amrov_nav.nodes.util import header, run


def rpy(q):
    r = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    p = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return r, p, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rotate(q, v):
    """body -> world"""
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return (R @ np.array([v.x, v.y, v.z])).tolist()


class StonefishBridge(Node):
    def __init__(self):
        super().__init__("stonefish_bridge")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.json_port, self.dvl_port, self.n_thr = p("json_port", 9002), p("dvl_port", 16171), p("n_thrusters", 8)
        self.scale = float(os.environ.get("AMROV_SIM_DVL_SCALE", 1.03))
        self.misalign = math.radians(float(os.environ.get("AMROV_SIM_DVL_MISALIGN", 2.0)))
        self.odom, self.imu, self.dvl, self.state, self.dvl_on = None, None, None, None, True
        self.fresh = threading.Event()
        self.t0 = time.time()
        self.p_thr = self.create_publisher(Float64MultiArray, "/stonefish/thrusters", 10)
        self.p_beam = self.create_publisher(SonarBeam, "/amrov/sonar/beam", 100)
        self.p_cam = self.create_publisher(CompressedImage, "/amrov/camera/compressed", 2)
        self.p_truth = self.create_publisher(Odometry, "/amrov/sim/truth", 10)
        self.create_subscription(Odometry, "/stonefish/odom", self.on_odom, 20)
        self.create_subscription(Imu, "/stonefish/imu", lambda m: setattr(self, "imu", m), 20)
        self.create_subscription(DVL, "/stonefish/dvl", self.on_dvl, 10)
        self.create_subscription(LaserScan, "/stonefish/msis/last_beam", self.on_beam, 100)
        self.create_subscription(Image, "/stonefish/camera/image_color", self.on_image, 2)
        self.create_subscription(String, "/amrov/sim/fault", lambda m: setattr(self, "dvl_on", m.data != "dvl_off"), 10)
        threading.Thread(target=self.json_server, daemon=True).start()
        threading.Thread(target=lambda: SimDevices.dvl_server(self), daemon=True).start()
        self.n = 0

    def on_odom(self, o):
        self.odom = o
        self.fresh.set()
        self.n += 1
        if self.n % 4 == 0:                                          # truth for the tests, in ENU
            q, pos = o.pose.pose.orientation, o.pose.pose.position
            t = Odometry()
            t.header = header(self, "odom")
            t.pose.pose.position.x, t.pose.pose.position.y, t.pose.pose.position.z = pos.y, pos.x, -pos.z
            qe = frames.quat_from_rpy(0, 0, frames.yaw_ned_to_enu(rpy(q)[2]))
            t.pose.pose.orientation.x, t.pose.pose.orientation.y, t.pose.pose.orientation.z, t.pose.pose.orientation.w = qe
            self.p_truth.publish(t)

    # ---- ArduPilot JSON interface: one reply per servo packet, with a newer physics state ----
    def json_server(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", self.json_port))
        sock.settimeout(1.0)
        import rclpy
        while rclpy.ok():
            try:
                data, addr = sock.recvfrom(256)
            except socket.timeout:
                continue
            if len(data) < 40 or struct.unpack_from("<H", data)[0] != 18458:
                continue
            pwm = struct.unpack_from("<16H", data, 8)
            if self.odom is None or self.imu is None:
                continue
            self.fresh.wait(0.05)
            self.fresh.clear()
            if not rclpy.ok():
                return
            self.p_thr.publish(Float64MultiArray(data=[max(-1.0, min(1.0, (u - 1500) / 400.0)) if u > 800 else 0.0 for u in pwm[:self.n_thr]]))
            o, i = self.odom, self.imu
            q, pos = o.pose.pose.orientation, o.pose.pose.position
            g, a = i.angular_velocity, i.linear_acceleration
            reply = dict(timestamp=time.time() - self.t0, imu=dict(gyro=[g.x, g.y, g.z], accel_body=[a.x, a.y, a.z]),
                         position=[pos.x, pos.y, pos.z], attitude=list(rpy(q)), velocity=rotate(q, o.twist.twist.linear))
            sock.sendto(("\n" + json.dumps(reply) + "\n").encode(), addr)

    # ---- DVL ----
    def on_dvl(self, m):
        self.dvl, self.state = m, True

    def dvl_report(self, dt):
        m = self.dvl
        valid = self.dvl_on and m.velocity_covariance[0] >= 0 and m.altitude > 0.05
        c, s = math.cos(self.misalign), math.sin(self.misalign)
        vx, vy = self.scale * (c * m.velocity.x - s * m.velocity.y), self.scale * (s * m.velocity.x + c * m.velocity.y)
        return dict(type="velocity", time=dt * 1000, vx=vx, vy=vy, vz=m.velocity.z, fom=0.002 if valid else 0.4,
                    altitude=m.altitude if valid else -1.0, velocity_valid=valid, status=0, format="json_v3.1")

    # ---- sonar: one beam per Stonefish ping ----
    def on_beam(self, s):
        r, inten = np.array(s.ranges[::-1]), np.array(s.intensities[::-1])       # Stonefish lists far -> near
        ticks = sonar.sample_period_ticks(s.range_max, 600)
        sample = (np.arange(600) + 0.5) * ticks * sonar.TICK * 750.0
        data = np.interp(sample, r, inten, left=0.0, right=0.0).clip(0, 255).astype(np.uint8).tobytes()
        echo = sonar.first_echo(data, ticks, min_range=0.6, threshold=int(os.environ.get("AMROV_SF_THRESHOLD", 40)))
        m = SonarBeam()
        m.header = header(self, "base_link")
        m.bearing = float(frames.wrap(-s.angle_min))                              # Stonefish: positive = clockwise from above
        m.range, m.range_max, m.intensities = float(echo if echo else -1.0), float(s.range_max), list(data)
        self.p_beam.publish(m)

    def on_image(self, im):
        import cv2
        img = np.frombuffer(bytes(im.data), np.uint8).reshape(im.height, im.width, 3)
        ok, jpg = cv2.imencode(".jpg", img[:, :, ::-1] if im.encoding == "rgb8" else img)
        if ok:
            m = CompressedImage()
            m.header, m.format, m.data = header(self, "camera_link"), "jpeg", jpg.tobytes()
            self.p_cam.publish(m)


def main():
    run(StonefishBridge)
