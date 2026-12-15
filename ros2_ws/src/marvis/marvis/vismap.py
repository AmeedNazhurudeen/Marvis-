"""Memory of the places already seen, made from the pictures themselves. No ROS, no markers on the reef.

Each stored picture keeps its ORB features (2011) and where they lie on the seabed. A new picture that shows ground seen before
says how far the position estimate has drifted since then. Positions are metres east / north of the launch point of the first visit."""
import math
import cv2
import numpy as np

FEATURES = 700
MIN_INLIERS = 14
INLIER_M = 0.06                  # a matched point must agree this well after the shift
FILE = "views.npz"


def describe(img):
    """-> (pixel positions N x 2, descriptors N x 32) of a bottom picture"""
    grey = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    points, desc = cv2.ORB_create(nfeatures=FEATURES, fastThreshold=7).detectAndCompute(grey, None)
    if desc is None:
        return np.zeros((0, 2), np.float32), np.zeros((0, 32), np.uint8)
    return np.array([p.pt for p in points], np.float32), desc


def register(centre, ground, desc, view):
    """how the new picture (features at `ground` by the present estimate) lies on a stored one -> dict or None"""
    if len(desc) < MIN_INLIERS or len(view["desc"]) < MIN_INLIERS:
        return None
    pairs = cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(desc, view["desc"], k=2)
    good = [p[0] for p in pairs if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]
    if len(good) < MIN_INLIERS:
        return None
    src = np.float32([ground[m.queryIdx] for m in good])
    dst = np.float32([view["ground"][m.trainIdx] for m in good])
    move, mask = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC, ransacReprojThreshold=INLIER_M, maxIters=2000, confidence=0.99)
    if move is None:
        return None
    inliers = int(mask.sum())
    scale, turn = math.hypot(move[0, 0], move[1, 0]), math.atan2(move[1, 0], move[0, 0])
    # the same ground from the same vehicle: it cannot look much bigger, smaller or rotated, or else the match is wrong
    if inliers < MIN_INLIERS or inliers < 0.35 * len(good) or not 0.85 < scale < 1.18 or abs(turn) > math.radians(20):
        return None
    shift = move @ np.array([centre[0], centre[1], 1.0]) - np.array(centre)
    return dict(dx=float(shift[0]), dy=float(shift[1]), inliers=inliers, turn_deg=math.degrees(turn), visit=view["visit"])


class Memory:
    def __init__(self):
        self.views = []

    def add(self, visit, t, centre, ground, desc):
        if len(desc) >= MIN_INLIERS:
            self.views.append(dict(visit=int(visit), t=float(t), centre=(float(centre[0]), float(centre[1])),
                                   ground=np.asarray(ground, np.float32), desc=desc))

    def locate(self, centre, ground, desc, reach, visit, t, min_age=15.0, earlier_visits_only=False, tries=10):
        """search stored views near `centre`. Older visits first (nearest the truth), then the nearest, then the oldest.
        Views from the last `min_age` seconds are left out: they have the same drift as the present and prove nothing."""
        near = []
        for v in self.views:
            d = math.hypot(v["centre"][0] - centre[0], v["centre"][1] - centre[1])
            if d > reach or not (v["visit"] < visit or (not earlier_visits_only and t - v["t"] > min_age)):
                continue
            near.append((v["visit"], int(d / 0.5), v["t"], len(near), v))
        for *_, view in sorted(near, key=lambda n: n[:4])[:tries]:
            found = register(centre, ground, desc, view)
            if found and math.hypot(found["dx"], found["dy"]) <= reach:
                return found
        return None

    def save(self, path):
        if not self.views:
            return
        meta = np.array([[v["visit"], v["t"], *v["centre"], len(v["desc"])] for v in self.views], np.float64)
        with open(path + ".tmp", "wb") as f:
            np.savez_compressed(f, meta=meta, ground=np.concatenate([v["ground"] for v in self.views]), desc=np.concatenate([v["desc"] for v in self.views]))
        import os
        os.replace(path + ".tmp", path)

    @classmethod
    def load(cls, path):
        out = cls()
        try:
            with np.load(path) as d:
                meta, ground, desc = d["meta"], d["ground"], d["desc"]
        except (OSError, ValueError, KeyError):
            return out
        at = 0
        for visit, t, x, y, n in meta:
            n = int(n)
            out.add(visit, t, (x, y), ground[at:at + n], desc[at:at + n])
            at += n
        return out


# ---- GPS: the boat gives the launch point; everything under water is metres east and north of the first launch ----
def to_enu(origin, lat, lon):
    return (lon - origin[1]) * 111320.0 * math.cos(math.radians(origin[0])), (lat - origin[0]) * 111320.0


def to_gps(origin, x, y):
    return origin[0] + y / 111320.0, origin[1] + x / (111320.0 * math.cos(math.radians(origin[0])))
