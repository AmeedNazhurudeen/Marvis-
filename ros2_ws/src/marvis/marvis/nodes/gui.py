"""MARVIS screen: AMROV's screen (pilot, map, sonar, photo map, sensors, files, settings) plus Planner, Survey and Coral pages.
http://127.0.0.1:8082  (this computer only)"""
import json
import os
import time
from urllib.parse import parse_qs, urlparse
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from marvis import survey
from amrov_gui import server


class MarvisGui(server.Gui):
    def __init__(self):
        self.mission, self.info, self.right, self.depth_img = {}, {}, None, None
        self.cellmap, self.cell_v, self.cell_epoch, self.last_stage = {}, 0, 0, None
        super().__init__()
        web = os.path.join(get_package_share_directory("marvis"), "web")
        self.static = {"/" + n: os.path.join(web, n) for n in os.listdir(web) if os.path.splitext(n)[1] in server.TYPES}
        latched = QoSProfile(depth=2000, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/marvis/mission", self.on_mission, 10)
        self.create_subscription(String, "/marvis/survey", lambda m: setattr(self, "info", json.loads(m.data)), 5)
        self.create_subscription(String, "/marvis/cells", self.on_cells, latched)
        self.create_subscription(CompressedImage, "/marvis/camera/down_right/compressed", lambda m: setattr(self, "right", bytes(m.data)), 2)
        self.create_subscription(CompressedImage, "/marvis/depth/compressed", lambda m: setattr(self, "depth_img", bytes(m.data)), 1)
        self.p_mission = self.create_publisher(String, "/marvis/cmd", 10)
        self.p_survey = self.create_publisher(String, "/marvis/survey_cmd", 10)
        self.get_logger().info(f"MARVIS screen: http://{self.host}:{self.port}")

    def on_mission(self, m):
        self.mission = json.loads(m.data)
        stage = (self.mission.get("stage"), self.mission.get("note"))
        if stage != self.last_stage:
            self.last_stage = stage
            self.event(f"mission: {stage[0]} - {stage[1]}" if stage[1] else f"mission: {stage[0]}")

    def on_cells(self, m):
        d = json.loads(m.data)
        with self.lock:
            if d.get("reset"):
                self.cellmap, self.cell_epoch = {}, self.cell_epoch + 1
                return
            self.cell_v += 1
            for i, j, *info in d["cells"]:
                self.cellmap[(i, j)] = (self.cell_v, info)

    def marvis_state(self, since, epoch):
        with self.lock:
            if epoch != self.cell_epoch:
                since = 0
            new = [[i, j, *info] for (i, j), (v, info) in self.cellmap.items() if v > since]
            return dict(mission=self.mission, survey=self.info, cells=new, cell_v=self.cell_v, epoch=self.cell_epoch)

    def command(self, path, d):
        if path in ("/marvis/cmd", "/marvis/survey"):
            if not isinstance(d, dict) or not isinstance(d.get("action"), str):
                return False
            if d["action"] not in ("correct", "record", "launch"):
                self.event("you: " + d["action"])
            (self.p_mission if path == "/marvis/cmd" else self.p_survey).publish(String(data=json.dumps(d)))
            return True
        return super().command(path, d)

    def handler(self):
        node = self
        base = super().handler()

        class H(base):
            def do_GET(self):
                u = urlparse(self.path)
                if not (u.path.startswith("/marvis/") or u.path in ("/right.jpg", "/depth.jpg")):
                    return super().do_GET()
                if not self.allowed():
                    return self.send(403, b"forbidden", "text/plain")
                q = parse_qs(u.query)
                try:
                    if u.path == "/marvis/state":
                        body = node.marvis_state(int(q.get("v", ["0"])[0]), int(q.get("e", ["0"])[0]))
                    elif u.path == "/marvis/preview":
                        p = survey.clean(json.loads(q.get("p", ["{}"])[0]))
                        origin = (p.get("x", 0.0), p.get("y", 0.0))
                        body = dict(plan=survey.plan(p, origin), compare=survey.compare(p))
                    elif u.path == "/right.jpg" and node.right:
                        return self.send(200, node.right, "image/jpeg")
                    elif u.path == "/depth.jpg" and node.depth_img:
                        return self.send(200, node.depth_img, "image/jpeg")
                    else:
                        return self.send(404, b"not found", "text/plain")
                except (ValueError, TypeError, KeyError, AttributeError):
                    return self.send(400, b"bad request", "text/plain")
                self.send(200, json.dumps(body).encode(), "application/json")

        return H


def main():
    rclpy.init()
    node = MarvisGui()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.httpd.shutdown()
        node.store.close()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
