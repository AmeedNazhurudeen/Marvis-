"""Takes the pictures. From the two bottom cameras it saves stereo pairs with position, maps which seabed squares were seen,
judges each square (coral.py), measures distance from the stereo pair, and corrects position drift by recognising ground
seen before (vismap.py). A "site" is a place with a launch point: it remembers its views and coverage from visit to visit.

In:  left /amrov/camera/down/compressed, right /marvis/camera/down_right/compressed, /amrov/odom, /amrov/dvl, /marvis/mission,
     /marvis/survey_cmd (launch, correct, report, record)
Out: /marvis/cells (changed squares), /marvis/survey (numbers), /marvis/coral_now, /marvis/fix, /marvis/depth/compressed"""
import base64
import csv
import json
import math
import os
import queue
import re
import threading
import time
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from marvis import coral, survey, vismap
from amrov_nav.nodes.util import header, jmsg, now_s, run

CAM_FORWARD, CAM_LEFT = 0.18, 0.06        # left camera position on the vehicle (metres); the right one is at -CAM_LEFT
BASELINE = 2 * CAM_LEFT
REVIEW_BELOW = 0.7
RECORD_STAGES = ("survey",)
MATCH_STAGES = ("descend", "check", "survey", "return")
MISSION_STAGES = ("transit",) + MATCH_STAGES
JUDGE_MAX_HEIGHT = 2.0       # from higher up a 0.25 m square is only a few pixels: not judged or matched
SEARCH_UNLOCKED = 6.0        # a later visit starts from the boat's GPS: search this far (m) until the ground is recognised


def rotation(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class View:
    """one downward picture: converts between pixels and places on the seabed (camera-to-bottom distance = height)"""

    def __init__(self, position, q, height, size, offset=(0.0, 0.0)):
        self.w, self.h = size
        self.f = (self.w / 2) / math.tan(survey.HFOV / 2)
        self.R = rotation(q)
        self.cam = np.array(position) + self.R @ np.array([CAM_FORWARD, CAM_LEFT, 0.0])
        self.cam[:2] += offset
        self.floor = self.cam[2] - height

    def ground_many(self, pixels):
        """N x 2 pixel positions -> N x 2 seabed positions"""
        p = np.asarray(pixels, float).reshape(-1, 2)
        rays = np.stack([-(p[:, 1] - self.h / 2) / self.f, -(p[:, 0] - self.w / 2) / self.f, -np.ones(len(p))], axis=1) @ self.R.T
        t = (self.floor - self.cam[2]) / rays[:, 2]
        return self.cam[:2] + t[:, None] * rays[:, :2]

    def ground(self, u, v):
        return tuple(self.ground_many([(u, v)])[0])

    def pixel(self, x, y):
        b = self.R.T @ (np.array([x, y, self.floor]) - self.cam)
        return self.w / 2 - self.f * b[1] / -b[2], self.h / 2 - self.f * b[0] / -b[2]


class SurveyNode(Node):
    def __init__(self):
        super().__init__("survey_node")
        import cv2
        self.cv2 = cv2
        p = lambda n, d: self.declare_parameter(n, d).value
        self.data = os.environ.get("MARVIS_DATA") or os.path.expanduser("~/marvis_data")
        self.screen = os.path.join(self.data, "screen")               # files listed on the Data page
        os.makedirs(self.screen, exist_ok=True)
        self.judge = coral.Judge(os.environ.get("MARVIS_MODELS") or os.path.join(self.data, "..", "models"))
        self.truth = None
        truth = p("truth_file", "")                                   # simulator only: what is really on the seabed
        if truth and os.path.isfile(truth):
            with open(truth) as f:
                self.truth = json.load(f)
        self.odom, self.odom_t, self.alt, self.alt_t = None, 0.0, None, 0.0
        self.right, self.right_t = None, 0.0
        self.mission, self.stage = {}, "idle"
        self.site = None                                              # set by "launch"
        self.memory, self.cells = vismap.Memory(), survey.Cells()
        self.offset = np.zeros(2)                                     # true position = DVL/IMU estimate + offset
        self.travel = 0.0
        self.changed, self.review = set(), {}
        self.last_shot, self.last_live = None, 0.0
        self.dive_dir, self.n_frames, self.recording = None, 0, False
        self.relief, self.stereo_height = None, None
        self.jobs = queue.Queue(maxsize=4)
        self.lock = threading.RLock()
        latched = QoSProfile(depth=2000, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_cells = self.create_publisher(String, "/marvis/cells", latched)
        self.p_info = self.create_publisher(String, "/marvis/survey", 5)
        self.p_now = self.create_publisher(String, "/marvis/coral_now", 5)
        self.p_fix = self.create_publisher(String, "/marvis/fix", QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.p_depth = self.create_publisher(CompressedImage, "/marvis/depth/compressed", 1)
        self.create_subscription(Odometry, "/amrov/odom", self.on_odom, 20)
        self.create_subscription(String, "/amrov/dvl", self.on_dvl, 10)
        self.create_subscription(String, "/marvis/mission", self.on_mission, 10)
        self.create_subscription(String, "/marvis/survey_cmd", self.on_cmd, 10)
        self.create_subscription(CompressedImage, "/amrov/camera/down/compressed", self.on_left, 1)
        self.create_subscription(CompressedImage, "/marvis/camera/down_right/compressed", self.on_right, 1)
        self.create_timer(1.0, self.publish)
        self.create_timer(30.0, self.save)
        self.send_all = True
        threading.Thread(target=self.worker, daemon=True).start()

    # ---- the site: launch point, remembered views, coverage ----
    def launch(self, name="reef-1", lat=None, lon=None):
        """the vehicle is at the launch point now. This becomes (0, 0) on the first visit; later visits are placed by the boat's GPS
        and then, more exactly, by recognising the ground"""
        if self.odom is None:
            self.get_logger().warn("launch point not set: no position estimate yet")
            return False
        name = re.sub(r"[^A-Za-z0-9_-]", "", str(name))[:32] or "reef-1"
        folder = os.path.join(self.data, "sites", name)
        os.makedirs(folder, exist_ok=True)
        try:
            with open(os.path.join(folder, "site.json")) as f:
                info = json.load(f)
        except (OSError, ValueError):
            info = {}
        gps = (lat, lon) if lat is not None and lon is not None else None
        origin = info.get("origin") or gps
        start = vismap.to_enu(origin, *gps) if origin and gps else (0.0, 0.0)
        with self.lock:
            visit = int(info.get("visits", 0)) + 1
            here = self.odom.pose.pose.position
            self.site = dict(name=name, folder=folder, origin=list(origin) if origin else None, gps=list(gps) if gps else None, visit=visit,
                             start=[round(start[0], 2), round(start[1], 2)], locked=visit == 1, committed=False, fixes=0, travel_at_fix=self.travel,
                             last_fix=None, seen_before={}, dirty=False)
            self.offset = np.array(start) - (here.x, here.y)
            self.memory = vismap.Memory.load(os.path.join(folder, vismap.FILE))
            try:
                with open(os.path.join(folder, "cells.json")) as f:
                    self.cells = survey.Cells.load(json.load(f))
            except (OSError, ValueError, KeyError):
                self.cells = survey.Cells()
            self.review, self.changed, self.dive_dir, self.send_all = {}, set(), None, True
            self.p_cells.publish(jmsg(dict(reset=True)))
        self.send_fix()
        self.get_logger().info(f"launch point set: site {name}, visit {visit}, {len(self.memory.views)} remembered views")
        return True

    def commit(self):
        """the first thing stored on a visit makes it count"""
        s = self.site
        if not s["committed"]:
            s["committed"] = True
            with open(os.path.join(s["folder"], "site.json"), "w") as f:
                json.dump(dict(origin=s["origin"], visits=s["visit"], last=time.strftime("%Y-%m-%d %H:%M"), last_gps=s["gps"]), f)

    def save(self):
        with self.lock:
            s = self.site
            if not s or not s["dirty"]:
                return
            s["dirty"] = False
            cells = self.cells.dump()
            memory = vismap.Memory()
            memory.views = list(self.memory.views)
        path = os.path.join(s["folder"], "cells.json")
        with open(path + ".tmp", "w") as f:
            json.dump(cells, f)
        os.replace(path + ".tmp", path)
        memory.save(os.path.join(s["folder"], vismap.FILE))

    def send_fix(self):
        self.p_fix.publish(jmsg(dict(dx=round(float(self.offset[0]), 3), dy=round(float(self.offset[1]), 3), home=self.site["start"] if self.site else None)))

    # ---- inputs ----
    def on_mission(self, m):
        d = json.loads(m.data)
        self.mission = d
        stage = d.get("stage", "idle")
        if stage in MISSION_STAGES and self.site is None:
            self.launch()
        if stage == "transit" and self.stage in ("idle", "done", "dive_done"):
            self.dive_dir = None                                     # a new dive gets its own folder
        if stage != self.stage and stage in ("done", "dive_done", "paused", "idle"):
            threading.Thread(target=self.save, daemon=True).start()
        self.stage = stage

    def on_odom(self, o):
        if self.odom is not None:
            a, b = self.odom.pose.pose.position, o.pose.pose.position
            step = math.hypot(b.x - a.x, b.y - a.y)
            if step < 0.5:
                self.travel += step
        self.odom, self.odom_t = o, now_s(self)

    def on_dvl(self, m):
        d = json.loads(m.data)
        if d.get("valid") and (d.get("altitude") or -1) > 0:
            self.alt, self.alt_t = d["altitude"], now_s(self)

    def on_right(self, m):
        self.right, self.right_t = bytes(m.data), now_s(self)

    def on_left(self, m):
        now = now_s(self)
        if self.odom is None or now - self.odom_t > 0.5 or self.alt is None or now - self.alt_t > 1.5 or not 0.25 < self.alt < 6.0:
            return
        o = self.odom.pose.pose
        pos = (o.position.x, o.position.y, o.position.z)
        q = (o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w)
        yaw = math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))
        planned = (self.mission.get("plan") or {}).get("params", {})
        near = self.recording or planned.get("mode") == "depth" or self.alt <= max(1.2, 1.6 * planned.get("height", 0.8))     # not on the way down
        record = self.recording or (self.stage in RECORD_STAGES and near)
        along = survey.footprint(self.alt)[1]
        step = along * (1 - planned.get("forward_overlap", 0.7))
        moved = self.last_shot is None or math.hypot(pos[0] - self.last_shot[0], pos[1] - self.last_shot[1]) > step \
            or abs(math.remainder(yaw - self.last_shot[2], 2 * math.pi)) > 0.35
        live = now - self.last_live > 1.0
        if not ((record and moved) or live):
            return
        if record and moved:
            self.last_shot = (pos[0], pos[1], yaw)
        self.last_live = now
        job = dict(left=bytes(m.data), right=self.right if now - self.right_t < 0.6 else None, pos=pos, q=q, yaw=yaw, alt=self.alt,
                   save=record and moved, t=time.time(), stage=self.stage, travel=self.travel)
        try:
            self.jobs.put_nowait(job)
        except queue.Full:
            if job["save"]:
                self.get_logger().warn("pictures are arriving faster than they can be processed", throttle_duration_sec=10.0)

    # ---- the slow work, off the ROS thread ----
    def worker(self):
        while True:
            job = self.jobs.get()
            try:
                self.process(job)
            except Exception as e:                    # one bad picture must not stop the survey
                self.get_logger().error(f"picture skipped: {e!r}", throttle_duration_sec=5.0)

    def process(self, job):
        cv2 = self.cv2
        left = cv2.imdecode(np.frombuffer(job["left"], np.uint8), cv2.IMREAD_COLOR)
        right = None if job["right"] is None else cv2.imdecode(np.frombuffer(job["right"], np.uint8), cv2.IMREAD_COLOR)
        h, w = left.shape[:2]
        if right is not None:
            self.stereo(left, right, (w / 2) / math.tan(survey.HFOV / 2))
        if self.site and job["alt"] <= JUDGE_MAX_HEIGHT and (job["stage"] in MATCH_STAGES or self.recording):
            self.recognise(left, job)
        view = View(job["pos"], job["q"], job["alt"], (w, h), self.offset)
        coral_here = 0
        if job["alt"] <= JUDGE_MAX_HEIGHT and (job["save"] or job["stage"] in ("check", "idle")):
            coral_here = self.judge_cells(left, view, keep=job["save"] and self.site is not None, near=min(1.0, 1.0 / job["alt"]))
        self.p_now.publish(jmsg(dict(coral=coral_here)))
        if job["save"] and self.site:
            self.save_frame(job, view)

    def recognise(self, img, job):
        """does this picture show ground seen before? If so, correct the position. Then remember the picture."""
        s = self.site
        h, w = img.shape[:2]
        pixels, desc = vismap.describe(img)
        if not len(desc):
            return
        view = View(job["pos"], job["q"], job["alt"], (w, h), self.offset)
        ground = view.ground_many(pixels)
        since = max(0.0, job["travel"] - s["travel_at_fix"])
        reach = SEARCH_UNLOCKED if not s["locked"] else min(5.0, 1.0 + 0.06 * since)
        found = self.memory.locate(view.cam[:2], ground, desc, reach, s["visit"], job["t"], earlier_visits_only=not s["locked"])
        if found:
            # the first recognition, or one after a long gap, is taken whole; in between they are smoothed
            gain = 1.0 if not s["locked"] or since > 3.0 else 0.5
            with self.lock:
                self.offset = self.offset + gain * np.array([found["dx"], found["dy"]])
                s.update(locked=True, fixes=s["fixes"] + 1, travel_at_fix=job["travel"],
                         last_fix=dict(size=round(math.hypot(found["dx"], found["dy"]), 2), visit=found["visit"], points=found["inliers"], t=job["t"]))
                if found["visit"] < s["visit"]:
                    s["seen_before"][found["visit"]] = s["seen_before"].get(found["visit"], 0) + 1
            self.send_fix()
            view = View(job["pos"], job["q"], job["alt"], (w, h), self.offset)
            ground = view.ground_many(pixels)
        # remember it, unless this is a later visit that has not found itself yet (its positions would mislead the next one)
        centre = view.cam[:2]
        mine = [v for v in self.memory.views[-6:] if v["visit"] == s["visit"]]
        fresh = all(math.hypot(v["centre"][0] - centre[0], v["centre"][1] - centre[1]) > 0.25 for v in mine)
        if fresh and (s["locked"] or job["travel"] - s["travel_at_fix"] > 25.0):
            with self.lock:
                self.commit()
                self.memory.add(s["visit"], job["t"], centre, ground, desc)
                s["dirty"] = True

    def judge_cells(self, img, view, keep, near=1.0):
        cv2 = self.cv2
        h, w = img.shape[:2]
        quad = [view.ground(u, v) for u, v in ((0, 0), (w, 0), (w, h), (0, h))]
        size = self.cells.size
        visit = self.site["visit"] if self.site else 1
        corals = 0
        for key in list(self.cells.inside(quad)):
            i, j = key
            src = np.array([view.pixel((i + a) * size, (j + b) * size) for a, b in ((0, 1), (1, 1), (1, 0), (0, 0))], np.float32)
            cu, cv_ = src.mean(axis=0)
            quality = round(near * (1.0 - math.hypot((cu - w / 2) / w, (cv_ - h / 2) / h)), 3)        # middle of a close picture is best
            old = self.cells.data.get(key)
            if old and old["last"] == visit and (old.get("checked") or old["q"] >= quality - 0.1):
                corals += old["label"] != "sand"
                continue
            dst = np.array([(0, 0), (coral.SIZE, 0), (coral.SIZE, coral.SIZE), (0, coral.SIZE)], np.float32)
            crop = cv2.warpPerspective(img, cv2.getPerspectiveTransform(src, dst), (coral.SIZE, coral.SIZE))
            label, conf = self.judge(crop)
            corals += label != "sand"
            if not keep:
                continue
            with self.lock:
                if self.cells.add(key, label, conf, quality, visit):
                    self.commit()
                    self.site["dirty"] = True
                    self.changed.add(key)
                    if conf < REVIEW_BELOW and len(self.review) < 60:
                        ok, jpg = cv2.imencode(".jpg", cv2.resize(crop, (112, 112)))
                        self.review[key] = dict(label=label, conf=round(conf, 2), jpg=base64.b64encode(jpg.tobytes()).decode())
                    elif conf >= REVIEW_BELOW:
                        self.review.pop(key, None)
        return int(corals)

    def stereo(self, left, right, f):
        cv2 = self.cv2
        gl, gr = (cv2.resize(cv2.cvtColor(i, cv2.COLOR_BGR2GRAY), None, fx=0.5, fy=0.5) for i in (left, right))
        sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=96, blockSize=7, P1=8 * 49, P2=32 * 49, uniquenessRatio=8,
                                     speckleWindowSize=60, speckleRange=2)
        disp = sgbm.compute(gl, gr).astype(np.float32) / 16.0
        good = disp > 1.0
        if good.mean() < 0.15:
            return
        dist = np.where(good, (f * 0.5) * BASELINE / np.maximum(disp, 1.0), 0)
        values = dist[good]
        lo, mid, hi = np.percentile(values, (5, 50, 95))
        self.stereo_height, self.relief = float(mid), float(hi - lo)
        shade = np.clip((dist - lo) / max(0.05, hi - lo), 0, 1)
        colour = cv2.applyColorMap((255 - shade * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
        colour[~good] = (30, 30, 30)
        ok, jpg = cv2.imencode(".jpg", colour)
        if ok:
            m = CompressedImage()
            m.header, m.format, m.data = header(self, "down_left"), "jpeg", jpg.tobytes()
            self.p_depth.publish(m)

    def gps(self, x, y):
        origin = self.site and self.site["origin"]
        if not origin:
            return "", ""
        lat, lon = vismap.to_gps(origin, x, y)
        return round(lat, 7), round(lon, 7)

    def save_frame(self, job, view):
        if self.dive_dir is None:
            self.dive_dir = os.path.join(self.data, "dives", time.strftime("dive_%Y-%m-%d_%H-%M-%S"))
            os.makedirs(os.path.join(self.dive_dir, "left"), exist_ok=True)
            os.makedirs(os.path.join(self.dive_dir, "right"), exist_ok=True)
            self.n_frames = 0
            with open(os.path.join(self.dive_dir, "frames.csv"), "w", newline="") as f:
                csv.writer(f).writerow(("frame", "time", "site", "visit", "x_m", "y_m", "lat", "lon", "depth_m", "height_m", "heading_deg",
                                        "right_image", "stereo_height_m"))
        self.n_frames += 1
        name = f"{self.n_frames:06d}.jpg"
        with open(os.path.join(self.dive_dir, "left", name), "wb") as f:
            f.write(job["left"])
        if job["right"] is not None:
            with open(os.path.join(self.dive_dir, "right", name), "wb") as f:
                f.write(job["right"])
        x, y = float(view.cam[0]), float(view.cam[1])
        with open(os.path.join(self.dive_dir, "frames.csv"), "a", newline="") as f:
            csv.writer(f).writerow((self.n_frames, round(job["t"], 2), self.site["name"], self.site["visit"], round(x, 3), round(y, 3), *self.gps(x, y),
                                    round(-job["pos"][2], 3), round(job["alt"], 3), round((90 - math.degrees(job["yaw"])) % 360, 1),
                                    int(job["right"] is not None), "" if self.stereo_height is None else round(self.stereo_height, 3)))

    # ---- screen ----
    def score(self):
        """simulator only: how often the answer matches what is really on the seabed"""
        if not self.truth:
            return None
        size, table = self.truth["size"], {(i, j): label for i, j, label in self.truth["cells"]}
        x0, y0, x1, y1 = self.truth["area"]
        n = right = coral_right = coral_n = health_right = health_n = 0
        for key, c in self.cells.data.items():
            x, y = self.cells.centre(*key)
            if not (x0 < x < x1 and y0 < y < y1) or abs(size - self.cells.size) > 1e-6:
                continue
            real = table.get(key, "sand")
            if real == "mixed":                        # only partly coral: neither answer is wrong
                continue
            n += 1
            right += c["label"] == real
            coral_right += (c["label"] == "sand") == (real == "sand")
            coral_n += 1
            if real != "sand" and c["label"] != "sand":
                health_n += 1
                health_right += c["label"] == real
        pct = lambda a, b: round(100.0 * a / b, 1) if b else None
        return dict(squares=n, all_pct=pct(right, n), coral_or_not_pct=pct(coral_right, coral_n), health_pct=pct(health_right, health_n), health_squares=health_n)

    def publish(self):
        with self.lock:
            keys = list(self.cells.data) if self.send_all else list(self.changed)
            self.send_all = False
            self.changed.clear()
            cells = []
            for k in keys:
                c = self.cells.data[k]
                cells.append([k[0], k[1], c["label"], c["conf"], c["first"], c["last"]])
            stats = self.cells.stats(REVIEW_BELOW)
            review = [dict(i=k[0], j=k[1], **v) for k, v in list(self.review.items())[:24]]
            plan = self.mission.get("plan")
            visit = self.site["visit"] if self.site else 1
            now_n, before_n, total = self.cells.covered(plan["corners"], visit) if plan else (0, 0, 0)
            score = self.score()
            site = None
            if self.site:
                s = self.site
                last = s["last_fix"] and dict(s["last_fix"], ago=round(time.time() - s["last_fix"]["t"]))
                site = dict(name=s["name"], visit=s["visit"], origin=s["origin"], start=s["start"], locked=s["locked"], fixes=s["fixes"], last_fix=last,
                            seen_before=s["seen_before"], views=len(self.memory.views))
        for k in range(0, len(cells), 4000):
            self.p_cells.publish(jmsg(dict(size=self.cells.size, cells=cells[k:k + 4000])))
        pct = lambda a: round(100.0 * a / total, 1) if total else 0.0
        self.p_info.publish(jmsg(dict(stats=stats, covered_pct=pct(now_n), covered_before_pct=pct(before_n), frames=self.n_frames,
                                      dive=os.path.basename(self.dive_dir or ""), review=review, models=self.judge.describe(), site=site,
                                      offset=[round(float(v), 2) for v in self.offset],
                                      stereo_height=self.stereo_height and round(self.stereo_height, 2), relief=self.relief and round(self.relief, 2),
                                      recording=self.recording, score=score)))

    def on_cmd(self, m):
        d = json.loads(m.data)
        a = d.get("action")
        if a == "launch":
            if self.stage in MISSION_STAGES or self.stage == "surface":
                self.get_logger().warn("launch point not changed: a mission is running")
                return
            try:
                lat, lon = (float(d[k]) if d.get(k) not in (None, "") else None for k in ("lat", "lon"))
                if lat is not None and lon is not None and not (abs(lat) <= 90 and abs(lon) <= 180):
                    raise ValueError("gps")
            except (ValueError, TypeError):
                self.get_logger().warn("launch point not set: GPS not understood")
                return
            self.save()
            self.launch(d.get("site", "reef-1"), lat, lon)
        elif a == "correct":
            key = (int(d["i"]), int(d["j"]))
            with self.lock:
                if self.cells.correct(key, d.get("label")):
                    self.changed.add(key)
                    if self.site:
                        self.site["dirty"] = True
                self.review.pop(key, None)
        elif a == "record":
            self.recording = bool(d.get("value"))
            if self.recording:
                if self.site is None:
                    self.launch()
                self.dive_dir = None
        elif a == "report":
            self.report()

    def report(self):
        cv2 = self.cv2
        stamp = time.strftime("%Y-%m-%d_%H-%M-%S")
        with self.lock:
            cells, stats = dict(self.cells.data), self.cells.stats(REVIEW_BELOW)
        if not cells:
            return
        s = self.cells.size
        with open(os.path.join(self.screen, f"report_{stamp}.csv"), "w", newline="") as f:
            out = csv.writer(f)
            out.writerow(("MARVIS coral report", stamp))
            out.writerow(("site", self.site["name"], "visit", self.site["visit"]) if self.site else ("site", ""))
            out.writerow(("models", json.dumps(self.judge.describe())))
            for k, v in stats.items():
                out.writerow((k, v))
            out.writerow(())
            out.writerow(("x_m", "y_m", "lat", "lon", "label", "confidence", "first_visit", "last_visit", "checked_by_person"))
            for (i, j), c in sorted(cells.items()):
                x, y = (i + 0.5) * s, (j + 0.5) * s
                out.writerow((x, y, *self.gps(x, y), c["label"], c["conf"], c["first"], c["last"], int(bool(c.get("checked")))))
        ids = np.array(list(cells))
        lo, hi = ids.min(axis=0), ids.max(axis=0)
        px = max(2, min(12, 2400 // int(max(hi - lo) + 1)))
        img = np.full(((hi[1] - lo[1] + 1) * px, (hi[0] - lo[0] + 1) * px, 3), 40, np.uint8)
        colour = dict(sand=(120, 170, 200), healthy=(80, 180, 60), bleached=(250, 250, 250))
        for (i, j), c in cells.items():
            x, y = (i - lo[0]) * px, (hi[1] - j) * px
            img[y:y + px, x:x + px] = colour[c["label"]]
        cv2.imwrite(os.path.join(self.screen, f"healthmap_{stamp}.png"), img)
        self.get_logger().info(f"report written: report_{stamp}.csv and healthmap_{stamp}.png")


def main():
    run(SurveyNode)
