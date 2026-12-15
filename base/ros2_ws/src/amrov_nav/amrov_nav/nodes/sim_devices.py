"""SIMULATION ONLY. Plays the role of the hardware around ArduSub SITL, using the REAL device protocols, so the real drivers
run unchanged: a Water Linked DVL (TCP JSON server) and a Ping360 (Ping protocol over UDP), plus a camera. Truth comes from
SITL (SIM_STATE) on a second MAVLink port. The DVL has a deliberate 3 % scale error and 2 degree mounting error, so odometry drifts."""
import json
import math
import os
import random
import socket
import threading
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from amrov_nav import frames, sonar, world
from amrov_nav.nodes.util import header, run


class SimDevices(Node):
    def __init__(self):
        super().__init__("sim_devices")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.mav_url, self.dvl_port, self.ping_port = p("truth_connection", "tcp:127.0.0.1:5762"), p("dvl_port", 16171), p("ping_port", 9092)
        self.scale, self.misalign = p("dvl_scale", float(os.environ.get("AMROV_SIM_DVL_SCALE", 1.03))), math.radians(p("dvl_misalign_deg", float(os.environ.get("AMROV_SIM_DVL_MISALIGN", 2.0))))
        self.noise = p("dvl_noise", 0.01)
        self.origin = (p("origin_lat", 8.5), p("origin_lon", 79.5))
        self.state, self.dvl_on = None, True                         # state = (x, y, depth, yaw_enu, vn, ve, vd)
        self.p_truth = self.create_publisher(Odometry, "/amrov/sim/truth", 10)
        self.p_cam = self.create_publisher(CompressedImage, "/amrov/camera/compressed", 2)
        self.create_subscription(String, "/amrov/sim/fault", self.on_fault, 10)
        for fn in (self.truth_loop, self.dvl_server, self.ping_server):
            threading.Thread(target=fn, daemon=True).start()
        self.create_timer(0.2, self.camera)

    def on_fault(self, m):
        self.dvl_on = m.data != "dvl_off"

    def truth_loop(self):
        from pymavlink import mavutil
        while rclpy.ok():
            try:
                m = mavutil.mavlink_connection(self.mav_url, source_system=254)
                if m.wait_heartbeat(timeout=10) is None:
                    raise TimeoutError("no heartbeat")
                m.mav.command_long_send(m.target_system, m.target_component, 511, 0, mavutil.mavlink.MAVLINK_MSG_ID_SIM_STATE, 20000, 0, 0, 0, 0, 0)
                while rclpy.ok():
                    s = m.recv_match(type="SIM_STATE", blocking=True, timeout=2)
                    if s is None:
                        raise TimeoutError("no SIM_STATE")
                    lat, lon = s.lat_int / 1e7, s.lon_int / 1e7
                    x = (lon - self.origin[1]) * 111320.0 * math.cos(math.radians(self.origin[0]))
                    y = (lat - self.origin[0]) * 111320.0
                    self.state = (x, y, -s.alt, frames.yaw_ned_to_enu(s.yaw), s.vn, s.ve, s.vd)
                    if rclpy.ok():
                        o = Odometry()
                        o.header = header(self, "odom")
                        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = x, y, s.alt
                        q = frames.quat_from_rpy(0, 0, self.state[3])
                        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
                        self.p_truth.publish(o)
            except Exception as e:
                if rclpy.ok():
                    self.get_logger().warn(f"truth link: {str(e)[:50]}", throttle_duration_sec=10.0)
                    time.sleep(1.0)

    # ---- Water Linked DVL emulator ----
    def dvl_report(self, dt):
        x, y, depth, yaw, vn, ve, vd = self.state
        fwd, left = frames.world_to_body(ve, vn, yaw)
        vx, vy = fwd, -left                                          # DVL frame: x forward, y right, z down
        c, s = math.cos(self.misalign), math.sin(self.misalign)
        vx, vy = self.scale * (c * vx - s * vy) + random.gauss(0, self.noise), self.scale * (s * vx + c * vy) + random.gauss(0, self.noise)
        altitude = world.FLOOR_DEPTH - depth
        valid = self.dvl_on and altitude > 0.05
        return dict(type="velocity", time=dt * 1000, vx=vx, vy=vy, vz=vd + random.gauss(0, self.noise), fom=0.002 if valid else 0.4,
                    altitude=altitude if valid else -1.0, velocity_valid=valid, status=0, format="json_v3.1")

    def dvl_server(self):
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", self.dvl_port))
        srv.listen(1)
        while rclpy.ok():
            conn, _ = srv.accept()
            last = time.time()
            try:
                while rclpy.ok():
                    time.sleep(0.1)
                    if self.state is None:
                        continue
                    now = time.time()
                    conn.sendall((json.dumps(self.dvl_report(now - last)) + "\n").encode())
                    last = now
            except OSError:
                conn.close()

    # ---- Ping360 emulator ----
    def sonar_range(self, bearing):
        """distance to the first surface along `bearing` (vehicle frame, counter-clockwise); 1000 = nothing"""
        x, y, depth, yaw = self.state[:4]
        return world.raycast(x + 0.15 * math.cos(yaw), y + 0.15 * math.sin(yaw), yaw + bearing)

    def ping_server(self):
        from brping import definitions as d, pingmessage
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", self.ping_port))
        parser = pingmessage.PingParser()

        def reply(addr, mid, **fields):
            msg = pingmessage.PingMessage(mid)
            for k, v in fields.items():
                setattr(msg, k, v)
            msg.pack_msg_data()
            sock.sendto(bytes(msg.msg_data), addr)

        while rclpy.ok():
            data, addr = sock.recvfrom(4096)
            for b in data:
                if parser.parse_byte(b) != pingmessage.PingParser.NEW_MESSAGE:
                    continue
                q = parser.rx_msg
                if q.message_id == d.COMMON_GENERAL_REQUEST:
                    if q.requested_id == d.COMMON_PROTOCOL_VERSION:
                        reply(addr, d.COMMON_PROTOCOL_VERSION, version_major=1, version_minor=0, version_patch=0, reserved=0)
                    elif q.requested_id == d.COMMON_DEVICE_INFORMATION:
                        reply(addr, d.COMMON_DEVICE_INFORMATION, device_type=2, device_revision=0, firmware_version_major=3, firmware_version_minor=3, firmware_version_patch=0, reserved=0)
                    elif q.requested_id == d.PING360_DEVICE_DATA:             # ping-python's Ping360.initialize() asks for this
                        reply(addr, d.PING360_DEVICE_DATA, mode=1, gain_setting=1, angle=0, transmit_duration=50, sample_period=889,
                              transmit_frequency=750, number_of_samples=1, data_length=1, data=b"\x00")
                elif q.message_id == d.PING360_TRANSDUCER and self.state is not None:
                    r = self.sonar_range(sonar.bearing(q.angle)) + random.gauss(0, 0.02)
                    max_r = sonar.sample_range(q.number_of_samples - 1, q.sample_period)
                    time.sleep(min(0.2, 2 * max_r / 1500.0 + 0.008))   # acoustic round trip + head step
                    reply(addr, d.PING360_DEVICE_DATA, mode=1, gain_setting=q.gain_setting, angle=q.angle, transmit_duration=q.transmit_duration,
                          sample_period=q.sample_period, transmit_frequency=q.transmit_frequency, number_of_samples=q.number_of_samples,
                          data_length=q.number_of_samples, data=world.echo(r, q.number_of_samples, q.sample_period))

    def camera(self):
        if self.state is None:
            return
        import cv2
        x, y, depth, yaw = self.state[:4]
        ok, jpg = cv2.imencode(".jpg", world.camera_view(x, y, yaw, depth))
        if ok:
            m = CompressedImage()
            m.header, m.format, m.data = header(self, "camera_link"), "jpeg", jpg.tobytes()
            self.p_cam.publish(m)


def main():
    run(SimDevices)
