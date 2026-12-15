"""Adaptive Ping360: follows what the vehicle is doing (/amrov/guidance) and sends the sonar settings on /amrov/sonar/config.
The screen can switch it off ({"auto": false, ...}) and set range and sector by hand."""
import collections
import json
import math
from rclpy.node import Node
from std_msgs.msg import String
from amrov_msgs.msg import SonarBeam
from amrov_nav import sonar_pilot
from amrov_nav.frames import wrap
from amrov_nav.nodes.util import jmsg, now_s, run


class SonarPilot(Node):
    def __init__(self):
        super().__init__("sonar_pilot_node")
        self.auto, self.g, self.g_t = True, {}, 0.0
        self.echoes = collections.deque(maxlen=200)
        self.map_range, self.sent, self.center = 10.0, None, 0.0
        self.full_done, self.full_since = 0.0, None
        self.pub = self.create_publisher(String, "/amrov/sonar/config", 10)
        self.p_state = self.create_publisher(String, "/amrov/sonar/status", 10)
        self.create_subscription(String, "/amrov/sonar/config", self.on_config, 10)
        self.create_subscription(String, "/amrov/guidance", self.on_guidance, 10)
        self.create_subscription(SonarBeam, "/amrov/sonar/beam", self.on_beam, 100)
        self.create_timer(0.3, self.tick)

    def on_config(self, m):
        d = json.loads(m.data)
        if "auto" in d:                                  # only the screen says this
            self.auto, self.sent = bool(d["auto"]), None

    def on_guidance(self, m):
        self.g, self.g_t = json.loads(m.data), now_s(self)

    def on_beam(self, b):
        if self.sent and self.sent["sector_deg"] >= 359:
            self.echoes.append(b.range if b.range > 0 else None)

    def tick(self):
        now = now_s(self)
        if not self.auto:
            self.p_state.publish(jmsg(dict(auto=False, why="set by hand")))
            return
        g, pose = self.g, self.g.get("pose")
        wps, i = g.get("waypoints") or [], g.get("index", 0)
        travelling = now - self.g_t < 1.0 and g.get("mode") in ("goto", "survey", "return") and not g.get("paused") and bool(pose) and i < len(wps)
        bearing, distance = 0.0, 0.0
        if travelling:
            dx, dy = wps[i][0] - pose[0], wps[i][1] - pose[1]
            distance = math.hypot(dx, dy)
            bearing = math.degrees(wrap(math.atan2(dy, dx) - pose[2])) if distance > 0.5 else 0.0
            if abs(math.degrees(wrap(math.radians(bearing - self.center)))) > 25:     # do not chase every small turn
                self.center = bearing
        self.map_range = sonar_pilot.auto_range(list(self.echoes), self.map_range)
        plan = sonar_pilot.choose(travelling, self.center, distance, g.get("nearest"), self.map_range, now - self.full_done > sonar_pilot.FULL_EVERY)
        if plan["sector_deg"] >= 359:                    # let an all-round look finish before narrowing again
            self.full_since = self.full_since or now
            if now - self.full_since > sonar_pilot.sweep_seconds(plan["range_m"], 360, plan["step_grad"]):
                self.full_done, self.full_since = now, None
        else:
            self.full_since = None
        cfg = {k: plan[k] for k in ("range_m", "sector_deg", "step_grad", "center_deg")}
        if cfg != self.sent:
            self.sent = cfg
            self.pub.publish(jmsg(cfg))
        self.p_state.publish(jmsg(dict(cfg, auto=True, why=plan["why"], sweep_s=round(sonar_pilot.sweep_seconds(cfg["range_m"], cfg["sector_deg"], cfg["step_grad"]), 1))))


def main():
    run(SonarPilot)
