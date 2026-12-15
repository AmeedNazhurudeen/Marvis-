"""Water Linked DVL A50/A125 driver (TCP JSON). Publishes /amrov/dvl and, if `feed_autopilot`, /amrov/dvl/delta for ArduSub.
Set feed_autopilot:=false when the BlueOS DVL extension already feeds the autopilot, so it is not fed twice."""
import json
import math
import socket
import threading
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, String
from amrov_nav import dvl, frames
from amrov_nav.nodes.util import jmsg, run


class DvlNode(Node):
    def __init__(self):
        super().__init__("dvl_node")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.host, self.port = p("host", "127.0.0.1"), p("port", dvl.PORT)
        self.mount_yaw, self.feed = p("mount_yaw_deg", 0.0), p("feed_autopilot", True)
        self.yaw, self.last_yaw, self.last_rx, self.last = None, None, 0.0, {}
        self.pub, self.p_delta = self.create_publisher(String, "/amrov/dvl", 10), self.create_publisher(Float64MultiArray, "/amrov/dvl/delta", 10)
        self.create_subscription(Odometry, "/amrov/odom", self.on_odom, 10)
        threading.Thread(target=self.reader, daemon=True).start()
        self.create_timer(0.5, self.watch)

    def on_odom(self, o):
        q = o.pose.pose.orientation
        self.yaw = frames.yaw_from_quat(q.x, q.y, q.z, q.w)

    def reader(self):
        while rclpy.ok():
            try:
                with socket.create_connection((self.host, self.port), timeout=3) as s:
                    self.get_logger().info(f"DVL connected {self.host}:{self.port}")
                    buf = ""
                    while rclpy.ok():
                        data = s.recv(4096)
                        if not data:
                            raise ConnectionError("closed")
                        reports, buf = dvl.parse_lines(buf + data.decode("utf-8", "ignore"))
                        for r in reports:
                            self.on_report(r)
            except (OSError, ConnectionError) as e:
                self.get_logger().warn(f"DVL link: {str(e)[:50]}, retrying", throttle_duration_sec=10.0)
                time.sleep(1.0)

    def on_report(self, report):
        v = dvl.velocity_report(report)
        if v is None or not rclpy.ok():
            return
        self.last_rx = time.time()
        self.last = dict(vx=v["vx"], vy=v["vy"], vz=v["vz"], altitude=v["altitude"], valid=v["valid"], confidence=v["confidence"])
        self.pub.publish(jmsg(self.last))
        # heading change since the previous report, as a rotation delta about the body z (down) axis
        dyaw = 0.0
        if self.yaw is not None and self.last_yaw is not None:
            dyaw = -frames.wrap(self.yaw - self.last_yaw)
        self.last_yaw = self.yaw
        if self.feed and v["valid"] and 0.0 < v["dt"] < 1.0:
            dx, dy, dz = dvl.position_delta(v, self.mount_yaw)
            self.p_delta.publish(Float64MultiArray(data=[v["dt"], 0.0, 0.0, dyaw, dx, dy, dz, v["confidence"]]))

    def watch(self):
        if time.time() - self.last_rx > 1.0:
            self.pub.publish(jmsg(dict(self.last, valid=False, stale=True)))


def main():
    run(DvlNode)
