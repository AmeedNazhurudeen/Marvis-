"""ROS 2 <-> ArduSub over MAVLink. ArduSub does the sensor fusion (EKF3: IMU + compass + depth + DVL) and the stabilisation.
In:  /amrov/cmd_vel (axes), /amrov/fc_cmd (JSON arm/mode), /amrov/dvl/delta (VISION_POSITION_DELTA fields)
Out: /amrov/odom + TF odom->base_link (the EKF estimate), /amrov/vehicle (JSON status)
`connection`: SITL tcp:127.0.0.1:5760 | via BlueOS udpin:0.0.0.0:14551 | serial /dev/ttyACM0,115200"""
import json
import math
import threading
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import TransformBroadcaster
from amrov_nav import frames
from amrov_nav.nodes.util import header, jmsg, now_s, run

CLAMP = lambda v, lo, hi: int(max(lo, min(hi, v)))


class AutopilotLink(Node):
    def __init__(self):
        super().__init__("autopilot_link")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.conn, self.n_thr = p("connection", "tcp:127.0.0.1:5760"), p("n_thrusters", 6)
        self.set_origin, self.olat, self.olon = p("set_origin", True), p("origin_lat", 8.5), p("origin_lon", 79.5)
        self.lock = threading.Lock()
        self.mav, self.S, self.t, self.texts, self.leak = None, {}, {}, [], False
        self.cmd, self.cmd_t = (0.0, 0.0, 0.0, 0.0), 0.0
        self.create_subscription(Twist, "/amrov/cmd_vel", self.on_cmd, 10)
        self.create_subscription(String, "/amrov/fc_cmd", self.on_fc, 10)
        self.create_subscription(Float64MultiArray, "/amrov/dvl/delta", self.on_delta, 10)
        self.p_odom, self.p_veh = self.create_publisher(Odometry, "/amrov/odom", 10), self.create_publisher(String, "/amrov/vehicle", 10)
        self.tf = TransformBroadcaster(self)
        threading.Thread(target=self.reader, daemon=True).start()
        self.create_timer(0.05, self.tick)
        self.create_timer(0.2, self.status)
        self.create_timer(1.0, self.beat)

    def reader(self):
        from pymavlink import mavutil
        M = mavutil.mavlink
        m = None
        while rclpy.ok():
            try:
                if m is not None:                                    # a half-open old link would keep ArduSub's only TCP slot
                    m.close()
                    m = None
                m = mavutil.mavlink_connection(self.conn, source_system=255, source_component=190)
                if m.wait_heartbeat(timeout=10) is None:
                    raise TimeoutError("no heartbeat")
                with self.lock:
                    self.mav = m
                for mid, hz in ((M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20), (M.MAVLINK_MSG_ID_ATTITUDE, 20), (M.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 5),
                                (M.MAVLINK_MSG_ID_SYS_STATUS, 2), (M.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2)):
                    self.send(lambda x: x.mav.command_long_send(x.target_system, x.target_component, M.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 1e6 / hz, 0, 0, 0, 0, 0))
                self.get_logger().info(f"connected to ArduSub system {m.target_system} via {self.conn}")
                while rclpy.ok():
                    msg = m.recv_match(blocking=True, timeout=0.5)
                    if msg is None:
                        if time.time() - self.t.get("HEARTBEAT", time.time()) > 5:
                            raise TimeoutError("heartbeat lost")
                        continue
                    k = msg.get_type()
                    if k == "HEARTBEAT" and (msg.get_srcSystem() != m.target_system or msg.type == 6):
                        continue
                    with self.lock:
                        if k == "STATUSTEXT":
                            self.texts = (self.texts + [msg.text])[-8:]
                            self.leak = self.leak or "leak" in msg.text.lower()
                        else:
                            self.S[k], self.t[k] = msg, time.time()
            except Exception as e:                                   # retry for ever: the vehicle may be powered later
                with self.lock:
                    self.mav, self.S, self.t = None, {}, {}
                self.get_logger().warn(f"no autopilot link ({str(e)[:60]}), retrying")
                time.sleep(2.0)

    def send(self, fn):
        with self.lock:
            if self.mav is None:
                return False
            fn(self.mav)
            return True

    def beat(self):
        self.send(lambda m: m.mav.heartbeat_send(6, 8, 0, 0, 0))
        if self.set_origin and "LOCAL_POSITION_NED" not in self.S:  # without GPS the EKF needs an origin before it reports a position
            self.send(lambda m: m.mav.set_gps_global_origin_send(m.target_system, int(self.olat * 1e7), int(self.olon * 1e7), 0))

    def on_cmd(self, m):
        self.cmd, self.cmd_t = (m.linear.x, -m.linear.y, m.linear.z, -m.angular.z), time.time()   # MAVLink: y right, r clockwise

    def on_fc(self, msg):
        d = json.loads(msg.data)
        if "arm" in d:
            self.send(lambda m: m.mav.command_long_send(m.target_system, m.target_component, 400, 0, 1 if d["arm"] else 0, 0, 0, 0, 0, 0, 0))
        if "servo" in d:                                             # lights, camera tilt, gripper (MAV_CMD_DO_SET_SERVO)
            self.send(lambda m: m.mav.command_long_send(m.target_system, m.target_component, 183, 0, int(d["servo"]), CLAMP(d["pwm"], 1100, 1900), 0, 0, 0, 0, 0))
        if "mode" in d:
            def go(m):
                mp = m.mode_mapping()
                if d["mode"] in mp:
                    m.set_mode(mp[d["mode"]])
            self.send(go)

    def on_delta(self, msg):
        dt, roll, pitch, yaw, dx, dy, dz, conf = msg.data
        self.send(lambda m: m.mav.vision_position_delta_send(int(time.time() * 1e6), int(dt * 1e6), [roll, pitch, yaw], [dx, dy, dz], conf))

    def tick(self):
        fresh = time.time() - self.cmd_t < 0.4                       # dead man: stale commands become neutral
        x, y, z, r = self.cmd if fresh else (0.0, 0.0, 0.0, 0.0)
        self.send(lambda m: m.mav.manual_control_send(m.target_system, CLAMP(x * 1000, -1000, 1000), CLAMP(y * 1000, -1000, 1000), CLAMP(500 + z * 500, 0, 1000), CLAMP(r * 1000, -1000, 1000), 0))
        with self.lock:
            pos, att, new = self.S.get("LOCAL_POSITION_NED"), self.S.get("ATTITUDE"), self.t.get("LOCAL_POSITION_NED", 0)
        if not (pos and att) or new == getattr(self, "_last_pos", None):
            return
        self._last_pos = new
        x, y, z = frames.ned_to_enu(pos.x, pos.y, pos.z)
        yaw = frames.yaw_ned_to_enu(att.yaw)
        q = frames.quat_from_rpy(att.roll, -att.pitch, yaw)
        o = Odometry()
        o.header = header(self, "odom")
        o.child_frame_id = "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = x, y, z
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        fwd, left = frames.world_to_body(pos.vy, pos.vx, yaw)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = fwd, left, -pos.vz
        o.twist.twist.angular.z = -att.yawspeed
        self.p_odom.publish(o)
        tf = TransformStamped()
        tf.header = o.header
        tf.child_frame_id = "base_link"
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
        tf.transform.rotation = o.pose.pose.orientation
        self.tf.sendTransform(tf)

    def status(self):
        from pymavlink import mavutil
        with self.lock:
            S, linked, texts, leak = dict(self.S), self.mav is not None and "HEARTBEAT" in self.S, list(self.texts), self.leak
        hb, sy, sv, ek = S.get("HEARTBEAT"), S.get("SYS_STATUS"), S.get("SERVO_OUTPUT_RAW"), S.get("EKF_STATUS_REPORT")
        self.p_veh.publish(jmsg(dict(
            link=linked, armed=bool(hb and hb.base_mode & 128), mode=mavutil.mode_string_v10(hb) if hb else "?",
            voltage=sy.voltage_battery / 1000.0 if sy and sy.voltage_battery not in (0, 65535) else None,
            current=sy.current_battery / 100.0 if sy and sy.current_battery >= 0 else None,
            ekf_flags=ek.flags if ek else 0, has_position="LOCAL_POSITION_NED" in S, leak=leak,
            thrusters=[getattr(sv, f"servo{i}_raw") for i in range(1, self.n_thr + 1)] if sv else [], texts=texts,
            aux={i: getattr(sv, f"servo{i}_raw", 0) for i in range(9, 17)} if sv else {})))


def main():
    run(AutopilotLink)
