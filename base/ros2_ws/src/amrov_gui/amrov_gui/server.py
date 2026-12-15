"""AMROV control screen: pages for piloting, mapping and missions, sonar, photo map, sensors, saved files and settings.
http://127.0.0.1:8080
Bound to this computer only by default; `host:=0.0.0.0` exposes ARM and drive controls to everyone on the network (no password)."""
import base64
import collections
import json
import math
import os
import shutil
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from amrov_msgs.msg import SonarBeam
from amrov_gui.store import Store

TYPES = {".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".svg": "image/svg+xml"}
DOWNLOADS = {".csv": "text/csv", ".mp4": "video/mp4", ".jpg": "image/jpeg", ".png": "image/png", ".json": "application/json", ".map3d": "application/json"}


class Gui(Node):
    def __init__(self):
        super().__init__("amrov_gui")
        self.host = self.declare_parameter("host", "127.0.0.1").value
        self.port = self.declare_parameter("port", 8080).value
        self.web = os.path.join(get_package_share_directory("amrov_gui"), "web")
        self.lock = threading.Lock()
        data_dir = self.declare_parameter("data_dir", "").value or os.environ.get("AMROV_DATA_DIR") or os.path.join(os.environ.get("AMROV_ROOT", os.path.expanduser("~")), "amrov_data")
        self.store = Store(data_dir)
        self.static = {"/" + n: os.path.join(self.web, n) for n in os.listdir(self.web) if os.path.splitext(n)[1] in TYPES}
        self.seen, self.jpeg_down = {}, None
        self.history = collections.deque(maxlen=1800)                 # 15 minutes at 2 Hz, for the charts
        self.events, self.event_id, self.last_text, self.last_note = collections.deque(maxlen=200), 0, None, {}
        self.data = {"vehicle": {}, "dvl": {}, "guidance": {}, "odom": None}
        self.beams, self.seq, self.jpeg, self.map, self.map_v, self.last_hb = collections.deque(maxlen=400), 0, None, [], 0, 0.0
        sub = self.create_subscription
        sub(String, "/amrov/vehicle", lambda m: self.put("vehicle", json.loads(m.data)), 10)
        sub(String, "/amrov/dvl", lambda m: self.put("dvl", json.loads(m.data)), 10)
        self.tiles, self.tile_size, self.mv = {}, 2.56, 0
        sub(String, "/amrov/mosaic/tile", self.on_tile, QoSProfile(depth=400, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        sub(String, "/amrov/sonar/status", lambda m: self.put("sonar", json.loads(m.data)), 10)
        sub(String, "/amrov/guidance", lambda m: self.put("guidance", json.loads(m.data)), 10)
        sub(Odometry, "/amrov/odom", self.on_odom, 10)
        sub(SonarBeam, "/amrov/sonar/beam", self.on_beam, 100)
        sub(CompressedImage, "/amrov/camera/compressed", self.on_camera, 2)
        sub(CompressedImage, "/amrov/camera/down/compressed", self.on_down, 2)
        self.create_timer(0.5, self.record)
        sub(OccupancyGrid, "/map", self.on_map, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.p_cmd = self.create_publisher(String, "/amrov/ui_cmd", 10)
        self.p_man = self.create_publisher(Twist, "/amrov/manual", 10)
        self.p_sonar = self.create_publisher(String, "/amrov/sonar/config", 10)
        self.map3d, self.map3d_v = None, 0
        sub(String, "/amrov/map3d", self.on_map3d, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.httpd = ThreadingHTTPServer((self.host, self.port), self.handler())
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.get_logger().info(f"AMROV screen: http://{self.host}:{self.port}")

    def put(self, k, v):
        with self.lock:
            self.data[k], self.seen[k] = v, time.time()
        self.watch(k, v)

    def on_camera(self, m):
        self.jpeg, self.seen["camera"] = bytes(m.data), time.time()
        self.store.add_frame(self.jpeg)

    def on_down(self, m):
        self.jpeg_down, self.seen["down_camera"] = bytes(m.data), time.time()

    def event(self, text, level="info"):
        with self.lock:
            self.event_id += 1
            self.events.append((self.event_id, time.time(), level, text))

    def watch(self, key, v):
        """turn changes in the status streams into lines of the event list"""
        def changed(name, value):
            if self.last_note.get(name) == value:
                return False
            old, self.last_note[name] = self.last_note.get(name), value
            return old is not None
        if key == "vehicle":
            texts = v.get("texts") or []
            if texts and texts[-1] != self.last_text:
                new = texts[texts.index(self.last_text) + 1:] if self.last_text in texts else texts[-1:]
                self.last_text = texts[-1]
                for t in new:
                    self.event("autopilot: " + t)
            if changed("armed", v.get("armed")):
                self.event("armed" if v.get("armed") else "disarmed", "warn" if v.get("armed") else "info")
            if changed("mode", v.get("mode")):
                self.event(f"flight mode {v.get('mode')}")
            if changed("link", v.get("link")):
                self.event("autopilot link " + ("restored" if v.get("link") else "LOST"), "info" if v.get("link") else "bad")
            if changed("leak", v.get("leak")) and v.get("leak"):
                self.event("WATER LEAK reported by the vehicle", "bad")
        elif key == "guidance":
            for name in ("reason", "message"):
                if changed(name, v.get(name)) and v.get(name):
                    self.event(v[name], "warn" if name == "message" or "stop" in v[name] or "lost" in v[name] else "info")
        elif key == "dvl" and changed("dvl", bool(v.get("valid"))):
            self.event("DVL " + ("has bottom lock" if v.get("valid") else "lost the bottom"), "info" if v.get("valid") else "warn")

    def record(self):
        """twice a second: one point for the charts, one line in the log if it is on"""
        with self.lock:
            v, d, g, o = self.data["vehicle"], self.data["dvl"], self.data["guidance"], self.data["odom"]
        if not o or time.time() - self.seen.get("odom", 0) > 2:
            return
        alt = d.get("altitude") if d.get("valid") and (d.get("altitude") or -1) > 0 else None
        heading = (90.0 - math.degrees(o["yaw"])) % 360.0
        speed = math.hypot(o["forward"], o["left"])
        r = lambda x, n=3: None if x is None else round(x, n)
        with self.lock:
            self.history.append([round(time.time(), 1), r(o["depth"]), r(alt), r(speed), r(heading, 1), r(v.get("voltage"), 2), r(v.get("current"), 2),
                                 r(o.get("roll"), 1), r(o.get("pitch"), 1), r(g.get("nearest"), 2)])
        self.store.write_row(dict(time=time.strftime("%Y-%m-%dT%H:%M:%S"), x_m=r(o["x"]), y_m=r(o["y"]), depth_m=r(o["depth"]), height_above_bottom_m=r(alt),
                                  heading_deg=r(heading, 1), roll_deg=r(o.get("roll"), 1), pitch_deg=r(o.get("pitch"), 1), speed_m_s=r(speed),
                                  voltage_v=v.get("voltage"), current_a=v.get("current"), nearest_obstacle_m=r(g.get("nearest"), 2),
                                  flight_mode=v.get("mode"), armed=v.get("armed"), task=g.get("mode")))

    def on_odom(self, o):
        p, q, v = o.pose.pose.position, o.pose.pose.orientation, o.twist.twist.linear
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))       # + right side down
        pitch = -math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))                  # + nose up
        self.put("odom", dict(x=p.x, y=p.y, depth=-p.z, yaw=yaw, forward=v.x, left=v.y, up=v.z, roll=roll, pitch=pitch))

    def on_beam(self, b):
        with self.lock:
            self.seq += 1
            self.seen["sonar"] = time.time()
            d = bytes(b.intensities)
            self.beams.append((self.seq, round(b.bearing, 3), round(b.range, 2), round(b.range_max, 1), [max(d[i:i + 2]) for i in range(0, len(d), 2)]))

    def on_map(self, m):
        w, res, ox, oy = m.info.width, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        cells = [(round(ox + (i % w + 0.5) * res, 2), round(oy + (i // w + 0.5) * res, 2)) for i, v in enumerate(m.data) if v > 50]
        with self.lock:
            self.map, self.map_v = cells, self.map_v + 1

    def on_map3d(self, m):
        d = json.loads(m.data)
        self.seen["map3d"] = time.time()
        with self.lock:
            self.map3d, self.map3d_v = d, self.map3d_v + 1

    def on_tile(self, m):
        d = json.loads(m.data)
        with self.lock:
            self.mv += 1
            self.tiles[(d["i"], d["j"])], self.tile_size = (self.mv, base64.b64decode(d["png"])), d["size_m"]

    def mosaic_png(self):
        with self.lock:
            tiles = dict(self.tiles)
        import cv2
        import numpy as np
        from amrov_nav.mosaic import compose
        img = compose({k: cv2.imdecode(np.frombuffer(v[1], np.uint8), cv2.IMREAD_UNCHANGED) for k, v in tiles.items()})
        return None if img is None else cv2.imencode(".png", img)[1].tobytes()

    def state(self, since_beam, since_map, since_3d=0, since_mosaic=0, since_event=0):
        if time.time() - self.last_hb > 1.0:                          # tells guidance that an operator screen is open
            self.last_hb = time.time()
            self.p_cmd.publish(String(data='{"action": "heartbeat"}'))
        with self.lock:
            out = dict(self.data, beam_seq=self.seq, beams=[b[1:] for b in self.beams if b[0] > since_beam], map_version=self.map_v)
            if self.map_v != since_map:
                out["map"] = self.map
            now = time.time()
            out["age"] = {k: round(now - t, 1) for k, t in self.seen.items()}
            out["events"] = [e for e in self.events if e[0] > since_event]
            out["event_id"] = self.event_id
            out["record"] = self.store.status()
            out["map3d_version"] = self.map3d_v
            if self.map3d_v != since_3d:
                out["map3d"] = self.map3d
            out["mosaic_version"] = self.mv
            if self.mv != since_mosaic:
                out["mosaic"] = dict(size=self.tile_size, tiles=[[i, j, v] for (i, j), (v, _) in self.tiles.items()])
        return out

    def command(self, path, d):
        if path == "/cmd":
            if d.get("action") not in ("heartbeat", "aux"):
                extra = " ".join(f"{k}={v}" for k, v in d.items() if k not in ("action", "points"))
                self.event(f"you: {d.get('action')} {extra}".strip() + (f" ({len(d['points'])} points)" if "points" in d else ""))
            self.p_cmd.publish(String(data=json.dumps(d)))
        elif path == "/sonar":
            self.p_sonar.publish(String(data=json.dumps(d)))
        elif path == "/manual":
            t = Twist()
            c = lambda k: float(max(-1.0, min(1.0, float(d.get(k, 0.0)))))
            t.linear.x, t.linear.y, t.linear.z, t.angular.z = c("surge"), c("sway"), c("heave"), c("yaw")
            self.p_man.publish(t)
        elif path == "/record":
            if "log" in d:
                self.store.set_log(bool(d["log"]))
                self.event("telemetry log " + ("started" if d["log"] else "stopped"))
            if "video" in d:
                self.store.set_video(bool(d["video"]))
                self.event("camera recording " + ("started" if d["video"] else "stopped"))
        elif path == "/snapshot":
            return self.snapshot(d.get("what"), d.get("png"))
        elif path == "/mission/save":
            return self.store.save_mission(d.get("name", ""), d.get("points", []))
        elif path == "/file/delete":
            return self.store.delete(d.get("name"))
        else:
            return False
        return True

    def snapshot(self, what, png=None):
        when = time.strftime("%Y-%m-%d_%H-%M-%S")
        if what == "front" and self.jpeg:
            name, data = f"front_{when}.jpg", self.jpeg
        elif what == "down" and self.jpeg_down:
            name, data = f"down_{when}.jpg", self.jpeg_down
        elif what == "photomap":
            data = self.mosaic_png()
            name = f"photomap_{when}.png"
        elif what == "map3d" and self.map3d:
            name, data = f"map_{when}.map3d", json.dumps(self.map3d).encode()
        elif what == "sonar" and isinstance(png, str) and png.startswith("data:image/png;base64,"):     # drawn by the screen
            name, data = f"sonar_{when}.png", base64.b64decode(png.split(",", 1)[1])
        else:
            return False
        if data is None or not self.store.save(name, data):
            return False
        self.event(f"saved {name}")
        return True

    def handler(self):
        node = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send(self, code, body, ctype):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def send_file(self, path, name):
                self.send_response(200)
                self.send_header("Content-Type", DOWNLOADS[os.path.splitext(name)[1]])
                self.send_header("Content-Length", str(os.path.getsize(path)))
                self.send_header("Content-Disposition", f'attachment; filename="{name}"')
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                with open(path, "rb") as f:
                    shutil.copyfileobj(f, self.wfile)

            def allowed(self):
                """Reject DNS-rebinding when local only: the Host header must be this machine."""
                return node.host == "0.0.0.0" or self.headers.get("Host", "").split(":")[0] in ("127.0.0.1", "localhost", node.host)

            def do_GET(self):
                u = urlparse(self.path)
                if not self.allowed():
                    return self.send(403, b"forbidden", "text/plain")
                page = node.static.get("/index.html" if u.path == "/" else u.path)
                if page:
                    with open(page, "rb") as f:
                        return self.send(200, f.read(), TYPES[os.path.splitext(page)[1]] + "; charset=utf-8")
                if u.path == "/history":
                    with node.lock:
                        rows = list(node.history)
                    return self.send(200, json.dumps(rows).encode(), "application/json")
                if u.path == "/files":
                    return self.send(200, json.dumps(node.store.files()).encode(), "application/json")
                if u.path == "/file":
                    name = parse_qs(u.query).get("name", [""])[0]
                    p = node.store.path(name)
                    if p and os.path.isfile(p):
                        return self.send_file(p, name)
                if u.path == "/down.jpg" and node.jpeg_down:
                    return self.send(200, node.jpeg_down, "image/jpeg")
                if u.path == "/state":
                    q = parse_qs(u.query)
                    n = lambda k: int(q.get(k, ["0"])[0])
                    return self.send(200, json.dumps(node.state(n("beam"), n("map"), n("vox"), n("mos"), n("ev"))).encode(), "application/json")
                if u.path == "/tile":
                    q = parse_qs(u.query)
                    tile = node.tiles.get(tuple(int(q.get(k, ["0"])[0]) for k in ("i", "j")))
                    if tile:
                        return self.send(200, tile[1], "image/png")
                if u.path == "/mosaic.png":
                    png = node.mosaic_png()
                    if png:
                        return self.send(200, png, "image/png")
                if u.path == "/camera.jpg" and node.jpeg:
                    return self.send(200, node.jpeg, "image/jpeg")
                self.send(404, b"not found", "text/plain")

            def do_POST(self):
                # requiring application/json blocks cross-site form posts from other web pages
                if not self.allowed() or "application/json" not in self.headers.get("Content-Type", ""):
                    return self.send(403, b"forbidden", "text/plain")
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    limit = 3_000_000 if self.path == "/snapshot" else 65536
                    d = json.loads(self.rfile.read(max(0, min(n, limit))))
                    ok = node.command(self.path, d)
                except (ValueError, TypeError, KeyError, AttributeError, OSError):
                    return self.send(400, b"bad request", "text/plain")
                self.send(200 if ok else 404, b'{"ok": true}' if ok else b"not found", "application/json")

        return H


def main():
    rclpy.init()
    node = Gui()
    try:
        rclpy.spin(node)
    except Exception:
        if rclpy.ok():
            raise
    except KeyboardInterrupt:
        pass
    finally:
        node.httpd.shutdown()
        node.store.close()                        # finishes the log and video files
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
