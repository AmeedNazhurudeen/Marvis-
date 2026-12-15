"""3D route planning on the voxel map: A* that keeps a clearance from obstacles and the floor, then straight-line shortcuts.
Space the sensors have not seen yet counts as free (the node re-plans when something turns up). z is up, surface = 0."""
import heapq
import math
import numpy as np

CLIMB_COST = 1.3                                  # moving up or down counts as this much longer than moving level


TOP_MARGIN = 0.5                                  # m. The sonar looks at slices 0.5 m apart, so the real top may be this much higher


def solid_columns(cells, bottom, extra_top):
    """A sonar echo shows something is there, not how tall it is. Play safe: it stands on the bottom (we never go under it) and
    may reach `extra_top` cells above the highest echo."""
    tops = {}
    for i, j, k in cells:
        tops[(i, j)] = max(k, tops.get((i, j), k))
    return {(i, j, k) for (i, j), top in tops.items() for k in range(bottom, top + extra_top + 1)}


class Grid3D:
    def __init__(self, resolution, voxels, floor=None, clearance=0.6, v_clearance=0.45):
        self.res, self.clearance, self.v_clearance = resolution, clearance, v_clearance
        self.floor = {}                            # (i, j) -> highest cell that is part of the floor
        for (i, j), z in (floor or {}).items():
            self.floor[(i, j)] = int(math.floor((z - 1e-3) / resolution))
        hits = [tuple(v[:3]) for v in voxels]
        levels = [c[2] for c in hits] + list(self.floor.values())
        self.bottom, self.extra_top = min(levels, default=0) - 1, int(math.ceil(TOP_MARGIN / resolution))
        self.occupied = solid_columns(hits, self.bottom, self.extra_top)

    @classmethod
    def from_dict(cls, d, **kw):
        """from the live map (map3d): finer across than the planning cells, so several map columns fall into one cell"""
        res = d["zres"]
        down = lambda i, fine: int(math.floor((i + 0.5) * fine / res))
        voxels = {(down(c[0], d["res"]), down(c[1], d["res"]), k) for c in d["col"] for k in range(c[2], c[3] + 1)}
        floor = {}
        for f in d["floor"]:
            key = down(f[0], d["fres"]), down(f[1], d["fres"])
            floor[key] = max(f[2], floor.get(key, f[2]))
        return cls(res, voxels, floor, **kw)

    def empty(self):
        return not self.occupied and not self.floor

    def cell(self, p):
        return tuple(int(math.floor(v / self.res)) for v in p)

    def centre(self, c):
        return tuple((v + 0.5) * self.res for v in c)

    def bounds(self, points=()):
        """lowest and highest cell of the planning box: everything mapped (+0.4 m) and `points`, up to the surface"""
        cells = list(self.occupied) + [(i, j, k) for (i, j), k in self.floor.items()]
        m = int(round(0.4 / self.res))
        lo = [min(c[a] for c in cells) - m for a in range(3)]
        hi = [max(c[a] for c in cells) + m for a in range(3)]
        for p in points:
            c = self.cell(p)
            lo, hi = [min(lo[a], c[a]) for a in range(3)], [max(hi[a], c[a]) for a in range(3)]
        hi[2] = -1
        lo[2] = min(lo[2], -2)
        return lo, hi

    def inside(self, p):
        lo, hi = self.bounds()
        return all(lo[a] <= self.cell(p)[a] <= hi[a] for a in (0, 1))

    def ball(self, horizontal, vertical):
        """cell offsets within an ellipsoid"""
        h, v = int(horizontal / self.res), int(vertical / self.res)
        return np.array([(i, j, k) for i in range(-h, h + 1) for j in range(-h, h + 1) for k in range(-v, v + 1)
                         if (i * i + j * j) * (self.res / horizontal) ** 2 + (k * self.res / vertical) ** 2 <= 1.0 + 1e-9])

    def build(self, lo, hi, extra=(), scale=1.0):
        """(blocked, truly occupied) boolean arrays over the box lo..hi"""
        shape = tuple(hi[a] - lo[a] + 1 for a in range(3))
        solid = set(self.occupied) | {(i, j, k) for (i, j), k in self.floor.items()} | solid_columns([self.cell(p) for p in extra], self.bottom, self.extra_top)
        true = np.zeros(shape, bool)
        blocked = np.zeros(shape, bool)
        if solid:
            idx = np.array(list(solid)) - np.array(lo)
            for target, offsets in ((true, np.zeros((1, 3), int)), (blocked, self.ball(self.clearance * scale, self.v_clearance * scale))):
                pts = (idx[:, None, :] + offsets[None, :, :]).reshape(-1, 3)
                pts = pts[np.all((pts >= 0) & (pts < np.array(shape)), axis=1)]
                target[tuple(pts.T)] = True
        for (i, j), k in self.floor.items():       # everything under the floor
            a, b, c = i - lo[0], j - lo[1], k - lo[2]
            if 0 <= a < shape[0] and 0 <= b < shape[1] and c >= 0:
                blocked[a, b, :c + 1] = True
                true[a, b, :c + 1] = True
        return blocked, true

    def free_around(self, blocked, true, lo, point):
        """the vehicle is where it is: allow it to leave the clearance zone (but not through real obstacles)"""
        here = self.ball(self.clearance, self.v_clearance) + np.array(self.cell(point)) - np.array(lo)
        here = here[np.all((here >= 0) & (here < np.array(blocked.shape)), axis=1)]
        idx = tuple(here.T)
        blocked[idx] = true[idx]


def line_free(grid, blocked, lo, a, b):
    n = max(1, int(math.dist(a, b) / (grid.res * 0.5)))
    for k in range(n + 1):
        c = grid.cell([a[m] + (b[m] - a[m]) * k / n for m in range(3)])
        i = tuple(c[m] - lo[m] for m in range(3))
        if i[2] >= blocked.shape[2]:               # above the top cell is the water surface
            i = (i[0], i[1], blocked.shape[2] - 1)
        if all(0 <= i[m] < blocked.shape[m] for m in range(3)) and blocked[i]:
            return False
    return True


def clear(grid, path, scale=0.75):
    """Is this route of (x, y, z) points (first = vehicle) still free?"""
    if grid.empty():
        return True
    lo, hi = grid.bounds(path)
    blocked, true = grid.build(lo, hi, scale=scale)
    grid.free_around(blocked, true, lo, path[0])
    return all(line_free(grid, blocked, lo, a, b) for a, b in zip(path, path[1:]))


def plan(grid, start, goal, extra=()):
    """start, goal = (x, y, z). -> (waypoints ending at the goal, message), or (None, why there is no route)."""
    if grid.empty():
        return [goal], ""
    if math.dist(start[:2], goal[:2]) > 60.0:
        return None, "too far in one go: click a nearer point"
    far = not grid.inside(goal)
    goal = (goal[0], goal[1], min(goal[2], -0.1))
    start = (start[0], start[1], min(start[2], -0.1))
    lo, hi = grid.bounds((start, goal))
    blocked, true = grid.build(lo, hi, extra)
    grid.free_around(blocked, true, lo, start)
    index = lambda p: tuple(grid.cell(p)[a] - lo[a] for a in range(3))
    if far:                                                 # open water nobody has looked at yet: fine if nothing known is in the way
        return ([goal], "") if line_free(grid, blocked, lo, start, goal) else (None, "that point is outside the mapped area and something is in the way: click nearer")
    s, g, message = index(start), index(goal), ""
    if blocked[g]:
        free = np.argwhere(~blocked)
        d = np.linalg.norm((free - np.array(g)) * grid.res, axis=1) if len(free) else np.array([])
        if not len(free) or d.min() > 1.2:
            return None, "that point is inside or too close to an obstacle"
        g = tuple(int(v) for v in free[int(d.argmin())])
        goal, message = grid.centre([g[a] + lo[a] for a in range(3)]), "too close to an obstacle or the floor: going to the nearest safe point"

    pad = np.ones(tuple(n + 2 for n in blocked.shape), bool)        # solid border: no bounds checks in the search
    pad[1:-1, 1:-1, 1:-1] = blocked
    ny, nz = pad.shape[1], pad.shape[2]
    flat = pad.ravel().tolist()
    at = lambda c: (c[0] + 1) * ny * nz + (c[1] + 1) * nz + (c[2] + 1)
    moves = [(i * ny * nz + j * nz + k, math.sqrt(i * i + j * j + (CLIMB_COST * k) ** 2))
             for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if (i, j, k) != (0, 0, 0)]
    start_n, goal_n = at(s), at(g)
    flat[start_n] = False
    where = lambda n: (n // (ny * nz), n // nz % ny, n % nz)
    gx, gy, gz = where(goal_n)

    def guess(n):
        x, y, z = where(n)
        return 1.1 * math.sqrt((x - gx) ** 2 + (y - gy) ** 2 + (CLIMB_COST * (z - gz)) ** 2)

    queue, came, cost, done = [(0.0, start_n)], {start_n: None}, {start_n: 0.0}, set()
    while queue:
        _, c = heapq.heappop(queue)
        if c == goal_n:
            break
        if c in done:
            continue
        done.add(c)
        for step, length in moves:
            n = c + step
            if flat[n]:
                continue
            total = cost[c] + length
            if total < cost.get(n, 1e18):
                cost[n], came[n] = total, c
                heapq.heappush(queue, (total + guess(n), n))
    if goal_n not in came:
        return None, "no safe route to that point"
    nodes = [goal_n]
    while came[nodes[-1]] is not None:
        nodes.append(came[nodes[-1]])
    cells = [tuple(v - 1 + lo[a] for a, v in enumerate(where(n))) for n in reversed(nodes)]
    points = [start] + [grid.centre(c) for c in cells][1:-1] + [goal]
    out, i = [], 0
    while i < len(points) - 1:                     # jump to the furthest point visible in a straight line
        j = len(points) - 1
        while j > i + 1 and not line_free(grid, blocked, lo, points[i], points[j]):
            j -= 1
        out.append(points[j])
        i = j
    return out, message
