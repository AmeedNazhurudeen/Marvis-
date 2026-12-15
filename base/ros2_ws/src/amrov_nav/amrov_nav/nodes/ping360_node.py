"""Ping360 scanning sonar driver using Blue Robotics' ping-python. `device`: udp:<host>:<port> (BlueOS bridge, usually 9092)
or serial:/dev/ttyUSB0:115200. Publishes one /amrov/sonar/beam per head step. Reconfigure live on /amrov/sonar/config
(JSON: range_m, sector_deg, step_grad, center_deg)."""
import json
import threading
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from amrov_msgs.msg import SonarBeam
from amrov_nav import sonar
from amrov_nav.nodes.util import header, run


class Ping360Node(Node):
    def __init__(self):
        super().__init__("ping360_node")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.device = p("device", "udp:127.0.0.1:9092")
        self.cfg = dict(range_m=p("range_m", 10.0), sector_deg=p("sector_deg", 360.0), step_grad=p("step_grad", 2), center_deg=0.0)
        self.clockwise, self.offset = p("clockwise", True), p("offset_deg", 0.0)
        self.c, self.threshold, self.n = p("speed_of_sound", 1500.0), p("threshold", 90), p("samples", 600)
        self.pub = self.create_publisher(SonarBeam, "/amrov/sonar/beam", 50)
        self.create_subscription(String, "/amrov/sonar/config", self.on_cfg, 10)
        self.stop = False
        threading.Thread(target=self.loop, daemon=True).start()

    def on_cfg(self, msg):
        d = json.loads(msg.data)
        if "range_m" in d:
            self.cfg["range_m"] = float(max(2.0, min(50.0, d["range_m"])))
        if "sector_deg" in d:
            self.cfg["sector_deg"] = float(max(30.0, min(360.0, d["sector_deg"])))
        if "step_grad" in d:
            self.cfg["step_grad"] = int(max(1, min(10, d["step_grad"])))
        if "center_deg" in d:
            self.cfg["center_deg"] = float(d["center_deg"])

    def connect(self):
        from brping import Ping360
        dev = Ping360()
        kind, rest = self.device.split(":", 1)
        if kind == "udp":
            host, port = rest.rsplit(":", 1)
            dev.connect_udp(host, int(port))
        else:
            path, baud = rest.rsplit(":", 1)
            dev.connect_serial(path, int(baud))
        if not dev.initialize():
            raise ConnectionError("Ping360 did not answer")
        return dev

    def loop(self):
        while rclpy.ok() and not self.stop:
            try:
                dev = self.connect()
                self.get_logger().info(f"Ping360 connected on {self.device}")
                angle, direction, misses = 0, 1, 0
                while rclpy.ok() and not self.stop:
                    rng, sector, step = self.cfg["range_m"], self.cfg["sector_deg"], self.cfg["step_grad"]
                    ticks = sonar.sample_period_ticks(rng, self.n, self.c)
                    dev._gain_setting, dev._transmit_frequency, dev._number_of_samples = 1, 750, self.n
                    dev._sample_period, dev._transmit_duration = ticks, sonar.transmit_duration_us(rng, self.c)
                    reply = dev.transmitAngle(angle)
                    if reply is None or not hasattr(reply, "data"):
                        misses += 1
                        if misses > 3:
                            raise ConnectionError("no data")
                        continue
                    misses = 0
                    data = bytes(reply.data)
                    echo = sonar.first_echo(data, ticks, self.c, threshold=self.threshold)
                    m = SonarBeam()
                    m.header = header(self, "base_link")
                    m.bearing = float(sonar.bearing(angle, self.clockwise, self.offset))
                    m.range, m.range_max, m.intensities = float(echo if echo else -1.0), float(rng), list(data)
                    if not rclpy.ok():
                        return
                    self.pub.publish(m)
                    center = sonar.head_angle(self.cfg["center_deg"], self.clockwise, self.offset)
                    angle, direction = sonar.next_angle(angle, direction, step, sector, center)
            except Exception as e:
                if rclpy.ok():
                    self.get_logger().warn(f"Ping360: {str(e)[:60]}, retrying", throttle_duration_sec=10.0)
                    time.sleep(2.0)


def main():
    run(Ping360Node)
