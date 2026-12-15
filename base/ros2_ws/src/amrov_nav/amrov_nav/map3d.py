"""Live 3D map built only from the sensors (no prior map, no assumed size or depth). z is up, the water surface is z=0.

Sonar: every echo raises the odds that its small cell is solid, and every cell the beam passed through loses odds, so ghosts and
drift smears fade when seen through again. DVL altitude + depth give the bottom. The camera only adds colour (it cannot measure
distance)."""
import math
import numpy as np

HIT, MISS, LOW, HIGH, SOLID = 0.85, 0.4, -2.0, 3.5, 1.0         # log-odds: two echoes make a cell solid


class VoxelMap:
    def __init__(self, res=0.1, zres=0.2, fres=0.2):
        self.res, self.zres, self.fres = res, zres, fres          # sonar cells res x res x zres; bottom/explored tiles fres
        self.clear()

    def clear(self):
        self.odds, self.rgb, self.floor, self.seen, self.prev, self.changed = {}, {}, {}, set(), None, True

    def cell(self, x, y, z):
        return int(math.floor(x / self.res)), int(math.floor(y / self.res)), int(math.floor(z / self.zres))

    def _add(self, c, amount):
        old = self.odds.get(c, 0.0)
        new = self.odds[c] = max(LOW, min(HIGH, old + amount))
        self.changed |= (old >= SOLID) != (new >= SOLID)

    def add_beam(self, origin, z, hit):
        """One sonar ping: origin (x, y) of the sonar, its height z, hit (x, y) of the first echo or None."""
        if hit is None:                                            # silence proves nothing
            self.prev = None
            return
        dx, dy = hit[0] - origin[0], hit[1] - origin[1]
        rng = math.hypot(dx, dy)
        if rng < 0.05:
            return
        t = np.arange(0.3, rng - 0.25, self.res)                   # open water the beam crossed, stopping short of the echo
        if len(t):
            x, y = origin[0] + dx * t / rng, origin[1] + dy * t / rng
            k = int(math.floor(z / self.zres))
            for c in set(zip(np.floor(x / self.res).astype(int).tolist(), np.floor(y / self.res).astype(int).tolist())):
                if (c[0], c[1], k) in self.odds:
                    self._add((c[0], c[1], k), -MISS)
            tiles = set(zip(np.floor(x / self.fres).astype(int).tolist(), np.floor(y / self.fres).astype(int).tolist()))
            self.changed |= not tiles <= self.seen
            self.seen |= tiles
        cells = {self.cell(hit[0], hit[1], z)}
        if self.prev and abs(self.prev[2] - z) < 0.1:              # neighbouring echoes close together are one surface
            px, py = self.prev[0], self.prev[1]
            gap = math.hypot(hit[0] - px, hit[1] - py)
            if gap < 0.4:
                n = int(gap / (self.res * 0.5)) + 1
                cells |= {self.cell(px + (hit[0] - px) * m / n, py + (hit[1] - py) * m / n, z) for m in range(1, n + 1)}
                if self.cell(px, py, z) != self.cell(hit[0], hit[1], z):     # that one was counted last time
                    cells.discard(self.cell(px, py, z))
        for c in cells:
            self._add(c, HIT)
        self.prev = (hit[0], hit[1], z)

    def add_floor(self, x, y, z, radius=0.3):
        r, f = int(math.ceil(radius / self.fres)), self.fres
        ci, cj = int(math.floor(x / f)), int(math.floor(y / f))
        for i in range(ci - r, ci + r + 1):
            for j in range(cj - r, cj + r + 1):
                if math.hypot((i + 0.5) * f - x, (j + 0.5) * f - y) > radius:
                    continue
                tile = self.floor.get((i, j))
                if tile is None:
                    self.floor[(i, j)], self.changed = [z, 0.0, 0.0, 0.0, 0], True
                else:
                    self.changed |= abs(z - tile[0]) > 0.1
                    tile[0] += 0.3 * (z - tile[0])

    def solid(self):
        return [c for c, v in self.odds.items() if v >= SOLID]

    def colour(self, eye, yaw, image, hfov, max_range=8.0, bin_px=10, slack=0.4):
        """eye = camera position (x, y, z), image = RGB array. Each visible cell takes the colour of the pixel it projects onto;
        cells hidden behind a nearer one are skipped."""
        items = [(self.rgb.setdefault(c, [0.0, 0.0, 0.0, 0]), ((c[0] + 0.5) * self.res, (c[1] + 0.5) * self.res, (c[2] + 0.5) * self.zres))
                 for c in self.solid()]
        items += [(None, ((i + 0.5) * self.fres, (j + 0.5) * self.fres, t[0]), t) for (i, j), t in self.floor.items()]
        if not items:
            return 0
        h, w = image.shape[:2]
        d = np.array([it[1] for it in items]) - np.array(eye)
        c, s = math.cos(yaw), math.sin(yaw)
        fwd, left, up = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]
        focal = (w / 2) / math.tan(hfov / 2)
        with np.errstate(divide="ignore", invalid="ignore"):
            u, v = w / 2 - focal * left / fwd, h / 2 - focal * up / fwd
        dist = np.linalg.norm(d, axis=1)
        seen = np.flatnonzero((fwd > 0.3) & (dist < max_range) & (u >= 0) & (u < w) & (v >= 0) & (v < h))
        nearest, painted = {}, 0
        for n in seen[np.argsort(dist[seen])]:
            px, py = int(u[n]), int(v[n])
            if dist[n] > nearest.setdefault((px // bin_px, py // bin_px), dist[n]) + slack:
                continue
            it = items[n]
            target, at = (it[0], 0) if it[0] is not None else (it[2], 1)
            target[at + 3] = min(target[at + 3] + 1, 10)            # running average that still follows changes
            for k in range(3):
                target[at + k] += (float(image[py, px, k]) - target[at + k]) / target[at + 3]
            painted += 1
        self.changed |= painted > 0
        return painted

    def columns(self, max_gap=4):
        """solid cells stacked into vertical pieces [i, j, k_low, k_high, r, g, b]; short gaps between scan depths are bridged"""
        stacks = {}
        for i, j, k in self.solid():
            stacks.setdefault((i, j), []).append(k)
        out = []
        for (i, j), ks in stacks.items():
            ks.sort()
            start = 0
            for n in range(1, len(ks) + 1):
                if n == len(ks) or ks[n] - ks[n - 1] > max_gap:
                    cols = [self.rgb[(i, j, k)] for k in ks[start:n] if self.rgb.get((i, j, k), [0, 0, 0, 0])[3]]
                    rgb = [int(sum(c[m] for c in cols) / len(cols)) for m in range(3)] if cols else [-1, -1, -1]
                    out.append([i, j, ks[start], ks[n - 1], *rgb])
                    start = n
        return out

    def to_dict(self):
        """compact form for the screen and the route planner; colour -1 = not seen by the camera yet"""
        floor = [[i, j, round(t[0], 2), *([int(t[1]), int(t[2]), int(t[3])] if t[4] else [-1, -1, -1])] for (i, j), t in self.floor.items()]
        return dict(res=self.res, zres=self.zres, fres=self.fres, col=self.columns(), floor=floor, seen=[list(c) for c in self.seen])
