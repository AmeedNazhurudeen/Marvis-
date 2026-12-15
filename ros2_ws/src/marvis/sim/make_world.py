"""Builds the simulated reef:  python3 make_world.py
  - a 10 x 10 m patch of seabed: the 6 x 6 m survey plot with 2 m around it, gentle relief. No markers: as on a real reef
  - coral as rounded, raised blobs in clusters (colonies), and three boulders for the sonar
Each blob's skin is a REAL photo from the NOAA TEST set (never used for training) on synthetic sand.
Writes meshes/, textures, marvis_reef.world.in and truth.json (what is really in each 0.25 m square).
If the NOAA photos are not there, drawn coral is used instead and truth.json says so."""
import glob
import json
import math
import os
import random
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "meshes")
ROOT = os.path.join(HERE, "..", "..", "..", "..")
NOAA = os.path.join(ROOT, "training", "data", "noaa", "test")
if not os.path.isdir(NOAA):                  # the full set is not downloaded: use the few photos kept in the repository
    NOAA = os.path.join(ROOT, "data", "reef_skins")
FLOOR = -4.0                   # seabed depth (m)
PLOT0, SIZE = -2.0, 10.0       # the seabed runs from -2 to 8 m east and north
RELIEF = 0.12
CELL = 0.25
PPM = 4096 / SIZE              # texture pixels per metre
GRID = 200                     # height samples along one side (5 cm apart)
BOULDERS = ((-1.4, 7.3, 0.45), (7.3, 7.3, 0.5), (7.3, -1.3, 0.4))
rng = random.Random(11)
np.random.seed(11)


def sand():
    """smooth pale sand with soft patches and a few small stones"""
    n = int(SIZE * PPM)
    low = cv2.resize(np.random.rand(40, 40).astype(np.float32), (n, n), interpolation=cv2.INTER_CUBIC)
    img = np.dstack([128 + 14 * low, 164 + 14 * low, 182 + 14 * low]).astype(np.float32)          # BGR
    img += cv2.GaussianBlur(np.random.normal(0, 9, (n, n)).astype(np.float32), (0, 0), 1.2)[..., None]
    img = np.clip(img, 0, 255).astype(np.uint8)
    for _ in range(int(SIZE ** 2 * 4)):
        v = rng.randrange(95, 165)
        cv2.circle(img, (rng.randrange(n), rng.randrange(n)), max(1, int(PPM * rng.uniform(0.004, 0.012))), (v, v + 8, v + 14), -1)
    return img


def load(cls):
    files = sorted(glob.glob(os.path.join(NOAA, cls, "*")))
    rng.shuffle(files)
    return files


def drawn(cls):
    img = np.full((224, 224, 3), (70, 90, 110) if cls == "healthy" else (215, 225, 232), np.uint8)
    for _ in range(260):
        v = rng.uniform(0.6, 1.25)
        base = (60, 120, 150) if cls == "healthy" else (225, 232, 238)
        cv2.circle(img, (rng.randrange(224), rng.randrange(224)), rng.randrange(4, 14), [min(255, int(c * v)) for c in base], -1)
    return img


def outline(theta, wobble):
    """radius factor of an irregular blob in direction theta"""
    return 1.0 + sum(a * np.cos(k * theta + p) for k, a, p in wobble)


def colonies(target=0.25):
    """blobs ("heads") grouped in colonies until about `target` of the seabed is coral. A colony is all healthy or all bleached."""
    heads, covered, colony = [], 0.0, 0

    def fits(x, y, r):
        if not (PLOT0 + 0.15 + r < x < PLOT0 + SIZE - 0.15 - r and PLOT0 + 0.15 + r < y < PLOT0 + SIZE - 0.15 - r):
            return False
        if any(math.hypot(x - bx, y - by) < r + br for bx, by, br in BOULDERS):
            return False
        return all(h["colony"] == colony or math.hypot(x - h["x"], y - h["y"]) > 1.2 * (r + h["r"]) for h in heads)

    for _ in range(3000):
        if covered >= target * SIZE ** 2:
            break
        label = "bleached" if rng.random() < 0.35 else "healthy"
        x, y = PLOT0 + rng.uniform(0, SIZE), PLOT0 + rng.uniform(0, SIZE)
        group = []
        for _ in range(rng.randrange(2, 7)):
            r = rng.uniform(0.13, 0.26)
            if group:
                base, a = rng.choice(group), rng.uniform(0, 2 * math.pi)
                x, y = base["x"] + 0.8 * (base["r"] + r) * math.cos(a), base["y"] + 0.8 * (base["r"] + r) * math.sin(a)
            if not fits(x, y, r):
                continue
            head = dict(x=x, y=y, r=r, h=min(0.12, 0.55 * r), label=label, colony=colony, angle=rng.uniform(0, 360),
                        wobble=[(k, rng.uniform(0.0, 0.11), rng.uniform(0, 6.3)) for k in (2, 3, 5)])
            group.append(head)
            heads.append(head)
            covered += math.pi * r * r
        colony += 1
    return heads


def box(head, reach=1.35):
    """pixel square around a head: (left, top, side, dx, dy from its centre)"""
    cx, cy = (head["x"] - PLOT0) * PPM, (PLOT0 + SIZE - head["y"]) * PPM
    side = int(2 * head["r"] * PPM * reach) + 2
    x0, y0 = int(round(cx - side / 2)), int(round(cy - side / 2))
    dy, dx = np.mgrid[y0:y0 + side, x0:x0 + side].astype(np.float32)
    return x0, y0, side, dx - cx, dy - cy


def window(img, x0, y0, side):
    """the part of `img` under a box, and the matching part of the box (boxes may stick out over the edge)"""
    a, b = max(x0, 0), max(y0, 0)
    c, d = min(x0 + side, img.shape[1]), min(y0 + side, img.shape[0])
    return (slice(b, d), slice(a, c)), (slice(b - y0, d - y0), slice(a - x0, c - x0))


def paint(img, heads, photos):
    """shadows first, then each blob with its photo skin. Returns the mask of each label."""
    shade = np.zeros(img.shape[:2], np.float32)
    for h in heads:
        x0, y0, side, dx, dy = box(h, 1.6)
        d = np.hypot(dx - 0.05 * PPM, dy - 0.05 * PPM) / (h["r"] * PPM * outline(np.arctan2(-dy, dx), h["wobble"]))
        on, part = window(img, x0, y0, side)
        shade[on] = np.maximum(shade[on], np.clip((1.35 - d) / 0.55, 0, 1).astype(np.float32)[part])
    img[:] = (img * (1.0 - 0.22 * cv2.GaussianBlur(shade, (0, 0), 4))[..., None]).astype(np.uint8)
    masks = {label: np.zeros(img.shape[:2], np.float32) for label in ("healthy", "bleached")}
    used = dict(healthy=0, bleached=0)
    for h in heads:
        label = h["label"]
        if photos[label]:
            photo = cv2.imread(photos[label][used[label] % len(photos[label])])
            used[label] += 1
        else:
            photo = drawn(label)
        x0, y0, side, dx, dy = box(h)
        turn = cv2.getRotationMatrix2D((112, 112), h["angle"], 1.0)
        skin = cv2.resize(cv2.warpAffine(photo, turn, (224, 224), borderMode=cv2.BORDER_REFLECT), (side, side), interpolation=cv2.INTER_CUBIC)
        r = h["r"] * PPM
        d = np.hypot(dx, dy) / (r * outline(np.arctan2(-dy, dx), h["wobble"]))
        alpha = np.clip((1.0 - d) * r / 5.0 + 0.5, 0, 1).astype(np.float32)
        lit = 0.74 + 0.32 * np.sqrt(np.clip(1.0 - d ** 2, 0, 1)) - 0.07 * np.clip((dx + dy) / r, -1, 1)         # darker rim, light from north-west
        skin = np.clip(skin * lit[..., None], 0, 255)
        on, part = window(img, x0, y0, side)
        a = alpha[part][..., None]
        img[on] = (img[on] * (1 - a) + skin[part] * a).astype(np.uint8)
        for other, mask in masks.items():
            mask[on] = np.maximum(mask[on], alpha[part]) if other == label else mask[on] * (1 - alpha[part])
    return masks


def heights(heads):
    """seabed height on a regular grid [north][east]"""
    line = np.linspace(PLOT0, PLOT0 + SIZE, GRID + 1)
    x, y = np.meshgrid(line, line)
    u, v = (x - PLOT0) / SIZE, (y - PLOT0) / SIZE
    edge = np.clip(6 * np.minimum(np.minimum(u, 1 - u), np.minimum(v, 1 - v)), 0, 1)
    z = FLOOR + 0.02 + RELIEF * edge * (0.5 + 0.25 * np.sin(x * 1.1) * np.cos(y * 0.8) + 0.25 * np.sin((x + y) * 0.55))
    dome = np.zeros_like(z)
    for h in heads:
        d = np.hypot(x - h["x"], y - h["y"]) / (h["r"] * outline(np.arctan2(y - h["y"], x - h["x"]), h["wobble"]))
        dome = np.maximum(dome, h["h"] * np.clip(1.0 - d ** 2, 0, 1) ** 0.6)
    return z + dome


def write_obj(name, texture, tx, ty, z, step):
    """one quarter of the seabed as a textured height grid, using every `step`-th height sample; image top = north, left = west"""
    half = GRID // 2
    spacing = SIZE / GRID
    north, east = np.gradient(z, spacing)
    n = half // step
    with open(os.path.join(OUT, name + ".mtl"), "w") as f:
        f.write(f"newmtl {name}\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nmap_Kd {texture}\n")
    with open(os.path.join(OUT, name + ".obj"), "w") as f:
        f.write(f"mtllib {name}.mtl\no {name}\n")
        for j in range(n + 1):
            for i in range(n + 1):
                gi, gj = tx * half + i * step, ty * half + j * step
                nx, ny = -east[gj, gi], -north[gj, gi]
                length = math.sqrt(nx * nx + ny * ny + 1)
                f.write(f"v {PLOT0 + gi * spacing:.4f} {PLOT0 + gj * spacing:.4f} {z[gj, gi]:.4f}\nvt {i / n:.5f} {j / n:.5f}\n"
                        f"vn {nx / length:.4f} {ny / length:.4f} {1 / length:.4f}\n")
        f.write("usemtl " + name + "\n")
        for j in range(n):
            for i in range(n):
                a, b, c, d = (j * (n + 1) + i + 1, j * (n + 1) + i + 2, (j + 1) * (n + 1) + i + 2, (j + 1) * (n + 1) + i + 1)
                f.write(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\nf {a}/{a}/{a} {c}/{c}/{c} {d}/{d}/{d}\n")


def truth_cells(masks):
    """what is really in each square: coral if at least half covered, 'mixed' (not scored) if only partly"""
    n = int(round(SIZE / CELL))
    share = {label: cv2.resize(mask, (n, n), interpolation=cv2.INTER_AREA) for label, mask in masks.items()}
    first = int(round(PLOT0 / CELL))
    out = []
    for row in range(n):
        for col in range(n):
            healthy, bleached = float(share["healthy"][row, col]), float(share["bleached"][row, col])
            if healthy + bleached >= 0.15:
                label = "mixed" if healthy + bleached < 0.5 else ("healthy" if healthy >= bleached else "bleached")
                out.append([first + col, first + n - 1 - row, label])
    return sorted(out)


def main():
    os.makedirs(OUT, exist_ok=True)
    for old in glob.glob(os.path.join(OUT, "*")):
        os.remove(old)
    photos = dict(healthy=load("CORAL"), bleached=load("CORAL_BL"))
    real = all(photos.values())
    heads = colonies()
    img = sand()
    masks = paint(img, heads, photos)
    z = heights(heads)
    half_px = img.shape[0] // 2
    models = []
    for tx in range(2):
        for ty in range(2):
            name = f"plot_{tx}{ty}"
            cv2.imwrite(os.path.join(OUT, name + ".png"), img[(1 - ty) * half_px:(2 - ty) * half_px, tx * half_px:(tx + 1) * half_px])
            write_obj(name, name + ".png", tx, ty, z, 1)                    # what the cameras see
            write_obj(name + "_c", name + ".png", tx, ty, z, 4)             # coarser, for physics, DVL and sonar
            models.append(name)

    world = ['<?xml version="1.0"?>', '<sdf version="1.6">', '  <world name="marvis_reef">',
             '    <physics type="ode"><max_step_size>0.002</max_step_size><real_time_update_rate>500</real_time_update_rate></physics>',
             '    <scene><ambient>0.72 0.75 0.78 1</ambient><background>0.04 0.17 0.24 1</background><shadows>false</shadows></scene>',
             '    <light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><diffuse>0.5 0.52 0.55 1</diffuse><direction>-0.35 0.3 -0.85</direction></light>']
    for name in models:
        mesh = lambda n: f"<mesh><uri>file://@MESHES@/{n}.obj</uri></mesh>"
        world.append(f'    <model name="{name}"><static>true</static><link name="link"><collision name="c"><geometry>{mesh(name + "_c")}</geometry></collision>'
                     f'<visual name="v"><geometry>{mesh(name)}</geometry></visual></link></model>')
    # unseen floor around the seabed: the DVL's slanted beams reach 1.6 m out when the vehicle is at the surface
    world.append(f'    <model name="dvl_floor"><static>true</static><pose>{PLOT0 + SIZE / 2} {PLOT0 + SIZE / 2} {FLOOR - 0.1} 0 0 0</pose><link name="link">'
                 '<collision name="c"><geometry><box><size>40 40 0.1</size></box></geometry></collision></link></model>')
    for k, (x, y, r) in enumerate(BOULDERS):
        world.append(f'    <model name="rock_{k}"><static>true</static><pose>{x} {y} {FLOOR + r} 0 0 0</pose><link name="link">'
                     f'<collision name="c"><geometry><sphere><radius>{r}</radius></sphere></geometry></collision><visual name="v"><geometry><sphere><radius>{r}</radius></sphere></geometry>'
                     '<material><ambient>0.3 0.26 0.22 1</ambient><diffuse>0.3 0.26 0.22 1</diffuse></material></visual></link></model>')
    world += ['    <gui><camera name="user_camera"><pose>3 -6.5 -0.6 0 0.45 1.5708</pose></camera></gui>', '  </world>', '</sdf>', '']
    with open(os.path.join(HERE, "marvis_reef.world.in"), "w") as f:
        f.write("\n".join(world))
    cells = truth_cells(masks)
    with open(os.path.join(HERE, "truth.json"), "w") as f:
        json.dump(dict(size=CELL, area=[PLOT0, PLOT0, PLOT0 + SIZE, PLOT0 + SIZE], floor=FLOOR,
                       coral_photos="NOAA test set" if real else "drawn", cells=cells), f)
    print(f"world written: {len(heads)} coral blobs, {sum(c[2] != 'mixed' for c in cells)} coral squares ({'real NOAA test photos' if real else 'DRAWN coral'})")


if __name__ == "__main__":
    main()
