"""Everything the screen saves (telemetry logs, camera video, snapshots, missions) lives in one folder. No ROS in here."""
import csv
import json
import math
import os
import re
import threading
import time

NAME = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_. -]{0,79}$")
KINDS = {".csv": "log", ".mp4": "video", ".jpg": "picture", ".png": "picture", ".json": "mission", ".map3d": "3D map"}
COLUMNS = ("time", "x_m", "y_m", "depth_m", "height_above_bottom_m", "heading_deg", "roll_deg", "pitch_deg", "speed_m_s", "voltage_v", "current_a",
           "nearest_obstacle_m", "flight_mode", "armed", "task")


def stamp():
    return time.strftime("%Y-%m-%d_%H-%M-%S")


class Store:
    def __init__(self, folder):
        self.folder = os.path.realpath(folder)
        os.makedirs(self.folder, exist_ok=True)
        self.lock = threading.Lock()
        self.log, self.log_file, self.log_name, self.log_rows = None, None, "", 0
        self.video, self.video_name, self.video_frames, self.video_due = None, "", 0, 0.0

    def path(self, name):
        """full path of a file in the folder, or None for any name that could point outside it"""
        if not isinstance(name, str) or not NAME.match(name) or os.path.splitext(name)[1] not in KINDS:
            return None
        return os.path.join(self.folder, name)

    def files(self):
        out = []
        for n in os.listdir(self.folder):
            p = self.path(n)
            if p and os.path.isfile(p):
                s = os.stat(p)
                out.append(dict(name=n, kind=KINDS[os.path.splitext(n)[1]], size=s.st_size, time=s.st_mtime))
        return sorted(out, key=lambda f: -f["time"])

    def delete(self, name):
        p = self.path(name)
        with self.lock:
            if not p or name in (self.log_name, self.video_name) or not os.path.isfile(p):
                return False
            os.remove(p)
        return True

    def save(self, name, data):
        p = self.path(name)
        if not p:
            return False
        with open(p, "wb") as f:
            f.write(data)
        return True

    def save_mission(self, name, points):
        clean = [dict(x=float(q["x"]), y=float(q["y"]), depth=float(q["depth"])) for q in points[:200]]
        if not clean or not all(math.isfinite(v) for q in clean for v in q.values()):
            return False
        return self.save(f"{str(name).strip() or 'mission ' + stamp()}.json", json.dumps(dict(points=clean), indent=1).encode())

    # ---- telemetry log ----
    def set_log(self, on):
        with self.lock:
            if on and self.log is None:
                self.log_name, self.log_rows = f"log_{stamp()}.csv", 0
                self.log_file = open(os.path.join(self.folder, self.log_name), "w", newline="")
                self.log = csv.writer(self.log_file)
                self.log.writerow(COLUMNS)
            elif not on and self.log is not None:
                self.log_file.close()
                self.log, self.log_name = None, ""

    def write_row(self, row):
        with self.lock:
            if self.log is not None:
                self.log.writerow([row.get(k, "") for k in COLUMNS])
                self.log_file.flush()
                self.log_rows += 1

    # ---- camera video ----
    def set_video(self, on):
        with self.lock:
            if on and not self.video_name:
                self.video_name, self.video_frames, self.video_due = f"camera_{stamp()}.mp4", 0, 0.0
            elif not on and self.video_name:
                if self.video is not None:
                    self.video.release()
                self.video, self.video_name = None, ""

    def add_frame(self, jpeg, fps=10):
        """written against the clock, so the video plays at the true speed even if the camera is slower"""
        if not self.video_name:
            return
        import cv2
        import numpy as np
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        with self.lock:
            if not self.video_name:
                return
            if self.video is None:
                self.video = cv2.VideoWriter(os.path.join(self.folder, self.video_name), cv2.VideoWriter_fourcc(*"avc1"), fps, (img.shape[1], img.shape[0]))
                self.video_size, self.video_due = (img.shape[1], img.shape[0]), time.time()
            if (img.shape[1], img.shape[0]) != self.video_size:
                img = cv2.resize(img, self.video_size)
            while self.video_due <= time.time():
                self.video.write(img)
                self.video_frames += 1
                self.video_due += 1.0 / fps

    def status(self):
        return dict(log=self.log_name, rows=self.log_rows, video=self.video_name, seconds=round(self.video_frames / 10.0), folder=self.folder)

    def close(self):
        self.set_log(False)
        self.set_video(False)
