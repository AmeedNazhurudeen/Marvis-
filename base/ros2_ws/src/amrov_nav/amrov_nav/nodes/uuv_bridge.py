"""SIMULATION ONLY (UUV Simulator / Gazebo). Stands in for the vehicle's hardware, so ArduSub and the real drivers run unchanged:
  ArduSub SITL servo PWM  --> the 8 Gazebo thrusters            (ArduPilot's JSON simulator interface, UDP 9002)
  Gazebo IMU + true pose  --> ArduSub SITL (it derives its own compass and depth from these)
  Gazebo DVL              --> Water Linked protocol server, TCP 16171 (read by the real dvl_node)
  Gazebo sonar ray scan   --> Ping360 protocol server, UDP 9092      (read by the real ping360_node, one head step at a time)
  Gazebo camera           --> /amrov/camera/compressed ; true pose --> /amrov/sim/truth (tests only)
The simulated DVL has a 3 % scale and 2 degree mounting error, so position drifts the way a real one does."""
import json
import math
import os
import socket
import struct
import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from std_msgs.msg import String
from uuv_gazebo_ros_plugins_msgs.msg import FloatStamped
from uuv_sensor_ros_plugins_msgs.msg import DVL
from amrov_nav import frames
from amrov_nav.nodes.sim_devices import SimDevices
from amrov_nav.nodes.util import header, run

# every ArduSub 6DOF motor's positive output is the opposite of the matching Gazebo thruster's positive thrust
MOTOR_SIGN = (-1, -1, -1, -1, -1, -1, -1, -1)
MAX_STEP = 0.008                  # s, longest time step ArduSub is ever given


def rpy(q):
    r = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    p = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return r, p, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class UuvBridge(Node):
    def __init__(self):
        super().__init__("uuv_bridge")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.json_port, self.dvl_port, self.ping_port = p("json_port", 9002), p("dvl_port", 16171), p("ping_port", 9092)
        self.scale = float(os.environ.get("AMROV_SIM_DVL_SCALE", 1.03))
        self.misalign = math.radians(float(os.environ.get("AMROV_SIM_DVL_MISALIGN", 2.0)))
        self.odom, self.imu, self.dvl, self.scan, self.state, self.dvl_on = None, None, None, None, None, True
        self.fresh = threading.Event()
        self.p_thr = [self.create_publisher(FloatStamped, f"/bluerov2/thrusters/id_{i}/input", 10) for i in range(8)]
        self.p_cam = self.create_publisher(CompressedImage, "/amrov/camera/compressed", 2)
        self.p_down = self.create_publisher(CompressedImage, "/amrov/camera/down/compressed", 2)
        self.p_truth = self.create_publisher(Odometry, "/amrov/sim/truth", 10)
        q = qos_profile_sensor_data
        self.create_subscription(Odometry, "/bluerov2/pose_gt", self.on_odom, q)
        self.create_subscription(Imu, "/bluerov2/imu", lambda m: setattr(self, "imu", m), q)
        self.create_subscription(DVL, "/bluerov2/dvl", self.on_dvl, q)
        self.create_subscription(LaserScan, "/bluerov2/ping360/scan", lambda m: setattr(self, "scan", m), q)
        self.create_subscription(Image, "/bluerov2/camera/image_raw", self.on_image, q)
        self.create_subscription(Image, "/bluerov2/down/image_raw", lambda m: self.on_image(m, self.p_down, "down_camera_link"), q)
        self.create_subscription(String, "/amrov/sim/fault", lambda m: setattr(self, "dvl_on", m.data != "dvl_off"), 10)
        for fn in (self.json_server, lambda: SimDevices.dvl_server(self), lambda: SimDevices.ping_server(self)):
            threading.Thread(target=fn, daemon=True).start()
        self.n = 0

    def on_odom(self, o):
        self.odom = o
        self.fresh.set()
        self.n += 1
        if self.n % 12 == 0:                                         # ground truth for the tests (~20 Hz)
            t = Odometry()
            t.header = header(self, "odom")
            t.pose.pose.position = o.pose.pose.position
            qz = frames.quat_from_rpy(0, 0, rpy(o.pose.pose.orientation)[2])
            t.pose.pose.orientation.x, t.pose.pose.orientation.y, t.pose.pose.orientation.z, t.pose.pose.orientation.w = qz
            self.p_truth.publish(t)

    # ---- ArduPilot JSON interface. Gazebo: x east, y north, z up, body forward-left-up. ArduPilot: NED, body forward-right-down ----
    def json_server(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", self.json_port))
        sock.settimeout(1.0)
        sent, count, since, last_stamp, worst, clock = None, 0, time.time(), None, 0.0, 0.0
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
            if not self.fresh.wait(1.0):                             # lock step: only ever answer with a NEW physics state
                continue                                             # (ArduSub asks again)
            self.fresh.clear()
            if not rclpy.ok():
                return
            o, i = self.odom, self.imu
            cmd = [s * max(-100.0, min(100.0, (u - 1500) / 4.0)) if u > 800 else 0.0 for s, u in zip(MOTOR_SIGN, pwm[:8])]
            count += 1
            if count == 1:
                self.get_logger().info("ArduSub is connected to the simulator")
            if count % 5 == 0 or sent is None:                       # thrusters at ~50 Hz
                for pub, value in zip(self.p_thr, cmd):
                    m = FloatStamped()
                    m.header.stamp = o.header.stamp
                    m.data = float(value)
                    pub.publish(m)
                sent = cmd
            pos, v, g, a = o.pose.pose.position, o.twist.twist.linear, i.angular_velocity, i.linear_acceleration
            roll, pitch, yaw = rpy(o.pose.pose.orientation)
            stamp = o.header.stamp.sec + o.header.stamp.nanosec * 1e-9
            step = max(0.0, stamp - last_stamp) if last_stamp is not None else 0.0
            worst, last_stamp = max(worst, step), stamp
            # ArduSub paces itself to the step it is given: after one stall (the 3-D window loading) long steps would keep it
            # slow and its position filter would diverge. So its clock never jumps more than MAX_STEP.
            clock += min(step, MAX_STEP)
            if count % 250 == 0:
                now = time.time()
                rate, since = 250.0 / max(1e-6, now - since), now
                self.get_logger().info(f"link: {rate:.0f} updates/s, largest simulated step {worst * 1000:.0f} ms, sim time {stamp:.0f} s")
                worst = 0.0
            reply = dict(timestamp=clock,
                         imu=dict(gyro=[g.x, -g.y, -g.z], accel_body=[a.x, -a.y, -a.z]),
                         position=[pos.y, pos.x, -pos.z], attitude=[roll, -pitch, frames.yaw_ned_to_enu(yaw)], velocity=[v.y, v.x, -v.z])
            sock.sendto(("\n" + json.dumps(reply) + "\n").encode(), addr)

    # ---- DVL: Plankton reports in the sensor frame (x down, y left, z forward) ----
    def on_dvl(self, m):
        self.dvl, self.state = m, True

    def dvl_report(self, dt):
        m = self.dvl
        valid = self.dvl_on and 0.05 < m.altitude < 60.0          # the plugin reports "inf" when it sees no bottom
        fwd, right, down = m.velocity.z, -m.velocity.y, m.velocity.x
        c, s = math.cos(self.misalign), math.sin(self.misalign)
        return dict(type="velocity", time=dt * 1000, vx=self.scale * (c * fwd - s * right), vy=self.scale * (s * fwd + c * right), vz=down,
                    fom=0.002 if valid else 0.4, altitude=m.altitude if valid else -1.0, velocity_valid=valid, status=0, format="json_v3.1")

    # ---- Ping360: the range for the head angle the driver asks for ----
    def sonar_range(self, bearing):
        s = self.scan
        if s is None:
            return 1000.0
        r = s.ranges[int(round((frames.wrap(bearing) - s.angle_min) / s.angle_increment)) % len(s.ranges)]
        return r if math.isfinite(r) else 1000.0

    def on_image(self, im, pub=None, frame="camera_link"):
        import cv2
        img = np.frombuffer(bytes(im.data), np.uint8).reshape(im.height, im.width, 3)
        ok, jpg = cv2.imencode(".jpg", img[:, :, ::-1] if im.encoding == "rgb8" else img)
        if ok:
            m = CompressedImage()
            m.header, m.format, m.data = header(self, frame), "jpeg", jpg.tobytes()
            (pub or self.p_cam).publish(m)


def main():
    run(UuvBridge)
