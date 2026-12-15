"""Area survey maths: lanes, estimates, dive splitting, and the map of seabed cells. No ROS in here.
Frame: x east, y north, metres (the vehicle's map frame). Heading is a compass angle for the lane direction (90 = east)."""
import math

HFOV = math.radians(80.0)        # horizontal view of one bottom camera under water (ASSUMED until calibrated)
ASPECT = 0.75                    # image height / width
TURN_S = 8.0                     # time lost at each lane end
REAL_PAIR_MB = 4.0               # one full-quality stereo pair from the real cameras (assumed)
DRIFT = 0.03                     # position drift per metre travelled: about what this simulator showed. Real figure not yet measured
LIMITS = dict(width=(1.0, 500.0), length=(1.0, 500.0), height=(0.5, 5.0), depth=(0.5, 45.0), side_overlap=(0.1, 0.8),
              forward_overlap=(0.3, 0.9), speed=(0.1, 0.7), dive_minutes=(3.0, 480.0), heading=(0.0, 360.0))
DEFAULTS = dict(width=6.0, length=6.0, height=0.8, depth=3.0, mode="height", side_overlap=0.5, forward_overlap=0.7, speed=0.3,
                dive_minutes=60.0, heading=90.0)


def clean(p):
    """a complete, bounded set of survey settings from whatever the screen sent"""
    out = dict(DEFAULTS)
    for k, v in (p or {}).items():
        if k in LIMITS:
            v = float(v)
            if not math.isfinite(v):
                raise ValueError(k)
            lo, hi = LIMITS[k]
            out[k] = max(lo, min(hi, v))
        elif k == "mode":
            out[k] = "depth" if v == "depth" else "height"
        elif k in ("x", "y"):
            v = float(v)
            if not math.isfinite(v) or abs(v) > 2000:
                raise ValueError(k)
            out[k] = v
    return out


def footprint(height):
    """(across, along) metres covered by one picture from this height"""
    across = 2.0 * height * math.tan(HFOV / 2)
    return across, across * ASPECT


def lane_offsets(width, swath, spacing):
    """centre lines across the area so that the strips cover all of `width`"""
    if width <= swath:
        return [width / 2]
    n = int(math.ceil((width - swath) / spacing - 1e-9)) + 1
    step = (width - swath) / (n - 1)
    return [swath / 2 + i * step for i in range(n)]


def to_map(origin, heading_deg, along, across):
    """along = down the lane, across = to the left of it, from the area's starting corner"""
    a = math.radians(90.0 - heading_deg)
    c, s = math.cos(a), math.sin(a)
    return origin[0] + c * along - s * across, origin[1] + s * along + c * across


def plan(p, origin=(0.0, 0.0), segment=5.0):
    """-> dict(waypoints [(x, y)], lanes, spacing, corners, estimate). Lanes are cut into pieces no longer than `segment`."""
    p = clean(p)
    h = p["height"]
    swath, along = footprint(h)
    spacing = swath * (1 - p["side_overlap"])
    offs = lane_offsets(p["width"], swath, spacing)
    pts = []
    for i, off in enumerate(offs):
        a, b = (0.0, p["length"]) if i % 2 == 0 else (p["length"], 0.0)
        n = max(1, int(math.ceil(p["length"] / segment - 1e-9)))
        for k in range(n + 1):
            pts.append(to_map(origin, p["heading"], a + (b - a) * k / n, off))
    path = len(offs) * p["length"] + (offs[-1] - offs[0])
    seconds = path / p["speed"] + TURN_S * 2 * (len(offs) - 1)
    pairs = int(math.ceil(path / (along * (1 - p["forward_overlap"]))))
    usable = max(60.0, p["dive_minutes"] * 60.0 * 0.85)           # 15 % kept back for the way there and home
    corners = [to_map(origin, p["heading"], a, b) for a, b in ((0, 0), (p["length"], 0), (p["length"], p["width"]), (0, p["width"]))]
    return dict(params=p, origin=list(origin), waypoints=[[round(x, 3), round(y, 3)] for x, y in pts], lanes=len(offs),
                spacing=round(offs[1] - offs[0] if len(offs) > 1 else spacing, 3), corners=[[round(x, 3), round(y, 3)] for x, y in corners],
                estimate=dict(area_m2=round(p["width"] * p["length"], 1), path_m=round(path, 1), seconds=round(seconds), pairs=pairs,
                              storage_gb=round(pairs * REAL_PAIR_MB / 1024, 2), dives=int(math.ceil(seconds / usable)),
                              drift_m=round(path * DRIFT, 1), swath_m=round(swath, 2), along_m=round(along, 2)))


def compare(p, heights=(0.5, 0.8, 1.5, 2.5, 4.0)):
    """the same area at other heights, so the operator sees what height costs"""
    out = []
    for h in heights:
        e = plan(dict(p, height=h))["estimate"]
        out.append(dict(height=h, path_m=e["path_m"], seconds=e["seconds"], pairs=e["pairs"], dives=e["dives"], swath_m=e["swath_m"]))
    return out


class Cells:
    """The seabed as squares of `size` metres: which were photographed and what the classifier said about each."""
    LABELS = ("sand", "healthy", "bleached")

    def __init__(self, size=0.25):
        self.size, self.data = size, {}

    def centre(self, i, j):
        return (i + 0.5) * self.size, (j + 0.5) * self.size

    def inside(self, quad):
        """cells lying completely inside a convex quad [(x, y) x4]"""
        xs, ys = [q[0] for q in quad], [q[1] for q in quad]

        def within(x, y):
            sign = 0
            for k in range(4):
                (ax, ay), (bx, by) = quad[k], quad[(k + 1) % 4]
                c = (bx - ax) * (y - ay) - (by - ay) * (x - ax)
                if c != 0:
                    if sign and (c > 0) != (sign > 0):
                        return False
                    sign = c
            return True

        s = self.size
        for i in range(int(math.floor(min(xs) / s)), int(math.ceil(max(xs) / s))):
            for j in range(int(math.floor(min(ys) / s)), int(math.ceil(max(ys) / s))):
                if all(within((i + dx) * s, (j + dy) * s) for dx in (0, 1) for dy in (0, 1)):
                    yield i, j

    def add(self, key, label, confidence, quality, visit=1):
        """keep the answer from the best view of each cell (nearest the middle of a picture). Operator corrections are final
        for that visit; a later visit looks again. `first` and `last` are the visits on which the cell was seen."""
        old = self.data.get(key)
        if old and old["last"] >= visit and (old.get("checked") or old["q"] >= quality):
            old["n"] += 1
            return False
        self.data[key] = dict(label=label, conf=round(float(confidence), 3), q=quality, n=(old["n"] if old else 0) + 1,
                              first=old["first"] if old else visit, last=visit)
        return True

    def correct(self, key, label):
        if key in self.data and label in self.LABELS:
            self.data[key].update(label=label, conf=1.0, checked=True)
            return True
        return False

    def stats(self, review_below=0.7):
        n = dict.fromkeys(self.LABELS, 0)
        unsure = 0
        for c in self.data.values():
            n[c["label"]] += 1
            unsure += c["conf"] < review_below
        coral = n["healthy"] + n["bleached"]
        area = self.size ** 2
        return dict(cells=len(self.data), area_m2=round(len(self.data) * area, 2), coral_cover_pct=round(100.0 * coral / len(self.data), 1) if self.data else 0.0,
                    bleached_pct=round(100.0 * n["bleached"] / coral, 1) if coral else 0.0, healthy=n["healthy"], bleached=n["bleached"], sand=n["sand"],
                    unsure=int(unsure))

    def covered(self, corners, visit):
        """of the planned rectangle: (cells seen on this visit, cells already seen on an earlier one, all cells)"""
        if len(corners) != 4:
            return 0, 0, 0
        total = list(self.inside([tuple(c) for c in corners]))
        seen = [self.data[k] for k in total if k in self.data]
        return sum(c["last"] == visit for c in seen), sum(c["first"] < visit for c in seen), len(total)

    def dump(self):
        return dict(size=self.size, cells=[[i, j, c["label"], c["conf"], c["q"], c["n"], bool(c.get("checked")), c["first"], c["last"]] for (i, j), c in self.data.items()])

    @classmethod
    def load(cls, d):
        out = cls(d["size"])
        for i, j, label, conf, q, n, checked, first, last in d["cells"]:
            out.data[(i, j)] = dict(label=label, conf=conf, q=q, n=n, checked=checked, first=first, last=last)
        return out
