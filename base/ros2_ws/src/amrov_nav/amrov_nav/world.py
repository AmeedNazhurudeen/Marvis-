"""SIMULATION ONLY: a rectangular test pool with a box and a pillar (ENU metres around the start point), sonar echoes and a camera view."""
import math
import random
import numpy as np

FLOOR_DEPTH = 4.0
POOL = (-6.0, 6.0, -4.0, 8.0)                     # xmin, xmax, ymin, ymax
BOX = (2.0, 3.4, 3.0, 4.4)
PILLAR = (-3.0, 3.5, 0.45)                        # x, y, radius


def _rect(x0, x1, y0, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


SEGMENTS = _rect(*POOL) + _rect(*BOX)


def raycast(x, y, ang, max_range=30.0):
    dx, dy = math.cos(ang), math.sin(ang)
    best = max_range
    for (ax, ay), (bx, by) in SEGMENTS:
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((ax - x) * ey - (ay - y) * ex) / den
        u = ((ax - x) * dy - (ay - y) * dx) / den
        if 0 < t < best and 0 <= u <= 1:
            best = t
    cx, cy, r = PILLAR
    b = dx * (x - cx) + dy * (y - cy)
    disc = b * b - ((x - cx) ** 2 + (y - cy) ** 2 - r * r)
    if disc >= 0:
        t = -b - math.sqrt(disc)
        if 0 < t < best:
            best = t
    return best


def wall_distance(px, py):
    """Distance from a point to the nearest true surface (for scoring the SLAM map)."""
    d = [abs(math.hypot(px - PILLAR[0], py - PILLAR[1]) - PILLAR[2])]
    for (ax, ay), (bx, by) in SEGMENTS:
        ex, ey = bx - ax, by - ay
        t = max(0.0, min(1.0, ((px - ax) * ex + (py - ay) * ey) / (ex * ex + ey * ey)))
        d.append(math.hypot(px - ax - t * ex, py - ay - t * ey))
    return min(d)


def echo(true_range, n_samples, ticks, c=1500.0, rng=random):
    """Intensity samples (0-255): noise floor, the wall echo with a short tail, and a weak double-bounce."""
    out = np.random.randint(0, 35, n_samples).astype(np.uint8)
    dr = ticks * 25e-9 * c / 2
    for mult, amp in ((1.0, 215), (2.0, 55)):
        i = int(true_range * mult / dr)
        for k, f in enumerate((1.0, 0.85, 0.6, 0.35)):
            if 0 <= i + k < n_samples:
                out[i + k] = max(out[i + k], int(amp * f * rng.uniform(0.9, 1.1)))
    return out.tobytes()


def camera_view(x, y, yaw, depth, width=320, height=180):
    """Column ray-cast pseudo-3D view of the pool in water colours."""
    img = np.zeros((height, width, 3), np.uint8)
    img[:height // 2] = (120, 90, 20)
    img[height // 2:] = (70, 80, 55)
    fov = math.radians(75)
    for col in range(width):
        a = yaw + fov / 2 - fov * col / (width - 1)
        r = raycast(x, y, a)
        h = int(min(height, height * 1.2 / max(r * math.cos(a - yaw), 0.15)))
        fade = math.exp(-r / 7.0)
        hit = (x + r * math.cos(a), y + r * math.sin(a))
        stripe = 0.75 if int((hit[0] + hit[1]) * 2) % 2 else 1.0
        colour = np.array((150, 150, 120)) * fade * stripe + np.array((110, 80, 15)) * (1 - fade)
        img[max(0, (height - h) // 2):min(height, (height + h) // 2), col] = colour
    return img                                          # BGR
