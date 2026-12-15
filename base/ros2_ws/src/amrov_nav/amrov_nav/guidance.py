"""Semi-autonomy. Runs above ArduSub (which stabilises and holds depth in ALT_HOLD). Output: surge, sway(+left), heave(+up), yaw(+CCW)
in -1..1, sent as MAVLink MANUAL_CONTROL. The operator always has priority."""
import math
from .frames import wrap, world_to_body

ZERO = dict(surge=0.0, sway=0.0, heave=0.0, yaw=0.0)


def clamp(v, lim):
    return max(-lim, min(lim, v))


def lawnmower(x, y, yaw, length, width, spacing):
    """Survey waypoints starting at (x,y): legs along `yaw`, stepping to the left by `spacing` until `width` is covered."""
    n = max(1, int(math.floor(width / spacing + 1e-6)) + 1)
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for i in range(n):
        off = i * spacing
        a = (x - s * off, y + c * off)
        b = (a[0] + c * length, a[1] + s * length)
        pts += [a, b] if i % 2 == 0 else [b, a]
    return pts[1:]                                       # the first point is where the vehicle already is


def implausible(speed, depth, jump, max_speed=2.0, max_depth=100.0, max_jump=1.5):
    """Why a position estimate cannot be true for this vehicle, or ''. speed m/s, depth m, jump m since the previous estimate."""
    if not all(math.isfinite(v) for v in (speed, depth, jump)):
        return "not a number"
    if speed > max_speed:
        return f"speed {speed:.1f} m/s"
    if not -3.0 < depth < max_depth:
        return f"depth {depth:.0f} m"
    if jump > max_jump:
        return f"jumped {jump:.1f} m"
    return ""


def obstacle_limit(pose, target, points, half_width=0.35, stop=0.8, slow=1.8):
    """0..1 speed scale from sonar points lying in the corridor between the vehicle and the target."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    dist = math.hypot(dx, dy)
    if dist < 0.2:
        return 1.0, None
    ux, uy = dx / dist, dy / dist
    nearest = None
    for px, py in points:
        along = (px - pose[0]) * ux + (py - pose[1]) * uy
        if 0.0 < along < min(slow, dist + stop) and abs(-(px - pose[0]) * uy + (py - pose[1]) * ux) < half_width:
            nearest = along if nearest is None else min(nearest, along)
    if nearest is None:
        return 1.0, None
    return max(0.0, min(1.0, (nearest - stop) / (slow - stop))), nearest


def guard(axes, pose, points, brake, keep=0.55, stop=0.8, slow=1.6, half_width=0.35):
    """Last safety layer on any motion command. Keeps `keep` metres from echoes (never moves closer, eases away); with `brake`
    (hand driving) it also slows down toward whatever lies in the direction of travel. -> (axes, True if it changed them)"""
    vx, vy = axes["surge"], axes["sway"]
    speed, limit, closest = math.hypot(vx, vy), 1.0, None
    for px, py in points:
        fx, fy = world_to_body(px - pose[0], py - pose[1], pose[2])
        d = math.hypot(fx, fy)
        if 0.05 < d < keep and (closest is None or d < closest[0]):
            closest = (d, fx / d, fy / d)
        elif brake and speed > 0.02 and d >= keep:
            along, side = (fx * vx + fy * vy) / speed, abs(fx * vy - fy * vx) / speed
            if 0.0 < along < slow and side < half_width:
                limit = min(limit, max(0.0, (along - stop) / (slow - stop)))
    vx, vy = vx * limit, vy * limit
    if closest:
        d, ux, uy = closest
        toward = max(0.0, vx * ux + vy * uy) + min(0.3, 0.1 + (keep - d))
        vx, vy = vx - toward * ux, vy - toward * uy
    out = dict(axes, surge=clamp(vx, 1.0), sway=clamp(vy, 1.0))
    return out, limit < 1.0 or closest is not None


class Guidance:
    def __init__(self, kp=0.55, kd=0.7, speed=0.45, tol=0.35, override=0.08, home=(0.0, 0.0)):
        self.kp, self.kd, self.speed, self.tol, self.override, self.home = kp, kd, speed, tol, override, home
        self.mode, self.paused, self.blocked, self.reason = "idle", False, False, ""
        self.wps, self.i, self.depth_target, self.yaw_target = [], 0, None, 0.0
        self.nearest = None
        self.leg = None                                  # where the current 3D leg started: (x, y, depth)
        self.levels, self.total, self.turned, self.last_yaw, self.back = [], 0, 0.0, None, 0.0
        self.alt_target, self.climb, self.max_depth = None, 0.0, 45.0   # hold this height above the bottom; never deeper than max_depth

    # ---- operator actions ----
    def hold(self, pose, depth, reason=""):
        self.mode, self.wps, self.i, self.paused, self.blocked, self.reason = "hold", [(pose[0], pose[1])], 0, False, False, reason
        self.yaw_target, self.depth_target, self.leg = pose[2], depth, None

    def goto(self, pose, depth, x, y, target_depth=None, path=None):
        """straight to (x, y), or along `path`: a planned route of (x, y) or (x, y, depth) points that ends at the goal"""
        self.hold(pose, depth if target_depth is None else target_depth)
        self.mode, self.wps = "goto", list(path) if path else [(x, y)]

    def reroute(self, path):
        self.wps, self.i, self.blocked, self.leg = list(path), 0, False, None

    def survey(self, pose, depth, length, width, spacing):
        self.hold(pose, depth)
        self.mode, self.wps = "survey", lawnmower(pose[0], pose[1], pose[2], length, width, spacing)

    def scan(self, pose, depth, levels):
        """3D scan: stay in place, visit each depth and turn once so the sonar and camera see all round at every level"""
        self.hold(pose, depth)
        self.mode, self.levels, self.total, self.turned, self.last_yaw, self.back = "scan", list(levels), len(levels), 0.0, None, depth

    def go_home(self, pose, depth, path=None):
        self.goto(pose, depth, *self.home, path=path)
        self.mode = "return"

    def cancel(self, reason=""):
        self.mode, self.wps, self.paused, self.blocked, self.reason = "idle", [], False, False, reason

    def resume(self):
        self.paused = False

    def set_depth(self, d):
        self.depth_target = max(0.0, d)
        self.wps = [w[:2] for w in self.wps]             # the operator's depth now replaces the planned depths
        self.alt_target = None

    # ---- control ----
    def update(self, pose, vel, depth, manual, points=(), deepest=None, altitude=None):
        """pose=(x,y,yaw) ENU, vel=(forward,left) m/s, depth m (+down), manual=dict of axes or None, deepest = lowest safe depth
        above the floor or None. Returns (axes, source)."""
        if manual is not None and max(abs(v) for v in manual.values()) > self.override:
            if self.mode != "idle":
                self.paused = True
            return dict(manual), "operator"
        if self.mode == "idle" or self.paused:
            return dict(ZERO), "none"
        out = dict(ZERO)
        floor = lambda d: min(d, self.max_depth, self.max_depth if deepest is None else deepest)
        wp = self.wps[self.i]
        tx, ty = wp[0], wp[1]
        dx, dy = tx - pose[0], ty - pose[1]
        dist = math.hypot(dx, dy)
        travelling = self.mode in ("goto", "survey", "return")
        wz = None                                        # depth of the waypoint, for 3D routes
        if travelling and len(wp) > 2:
            if self.leg is None:
                self.leg = (pose[0], pose[1], depth)
            x0, y0, z0 = self.leg
            length = math.hypot(tx - x0, ty - y0)
            progress = 1.0 if length < 0.3 else max(0.0, min(1.0, (length - dist + 0.4) / length))
            self.depth_target, wz = z0 + (wp[2] - z0) * progress, floor(wp[2])       # follow the straight line in 3D
        if self.alt_target is not None and self.mode != "scan":    # follow the bottom: depth comes from the DVL height
            ahead = travelling and self.nearest is not None and self.nearest < 1.8
            self.climb = min(3.0, self.climb + 0.03) if ahead else max(0.0, self.climb - 0.004)   # rising reef ahead: go over it
            wz = None
            if altitude is not None:
                self.depth_target = max(0.3, min(self.max_depth, depth + altitude - self.alt_target - self.climb))
        if self.mode == "scan":
            self.depth_target = self.levels[0]
        target = floor(self.depth_target if self.depth_target is not None else depth)
        # depth: ArduSub ALT_HOLD ignores throttle within its +-0.2 deadzone, so push outside it or stay neutral
        err = depth - target
        if abs(err) > 0.1:
            out["heave"] = math.copysign(min(0.65, 0.23 + 0.35 * abs(err)), err)
        tol = self.tol if self.i + 1 >= len(self.wps) else min(self.tol, 0.2)      # do not cut the corners of a planned route
        if travelling and dist < tol and (wz is None or abs(depth - wz) < 0.25):
            if self.i + 1 < len(self.wps):
                self.i, self.leg = self.i + 1, None
            else:
                self.hold(pose, self.depth_target if wz is None else wz, reason=f"{self.mode} complete")
                self.wps = [(tx, ty)]
            return out, "auto"
        limit, self.nearest = obstacle_limit(pose, (tx, ty), points) if travelling else (1.0, None)
        self.blocked = limit < 0.05
        if travelling and dist > 0.7:
            self.yaw_target = math.atan2(dy, dx)
        if self.mode == "scan":
            self.yaw_target = pose[2]
        yerr = wrap(self.yaw_target - pose[2])
        if abs(yerr) > math.radians(3):
            out["yaw"] = clamp(0.9 * yerr + math.copysign(0.08, yerr), 0.5)
        ex, ey = world_to_body(dx, dy, pose[2])
        turning = travelling and dist > 0.7 and abs(yerr) > math.radians(25)
        lag = 1.0 if wz is None else max(0.2, min(1.0, 1.0 - (abs(err) - 0.25) / 0.35))   # wait for the depth to catch up
        if self.alt_target is not None and travelling and altitude is not None:    # bottom rising faster than we climb: slow down
            lag = max(0.2, min(1.0, 1.0 - (self.alt_target - altitude - 0.2) / 0.6))
        out["surge"] = 0.0 if turning else clamp(self.kp * ex - self.kd * vel[0], self.speed * lag) * (limit if ex > 0 else 1.0)
        out["sway"] = clamp(self.kp * ey - self.kd * vel[1], self.speed * 0.8 * lag)
        if self.blocked:
            out["surge"], out["sway"] = min(0.0, out["surge"]), 0.0
        if self.mode == "scan":
            self.reason = f"3D scan: level {self.total - len(self.levels) + 1} of {self.total} ({target:.1f} m)"
            if self.last_yaw is not None or abs(err) < 0.2:
                if self.last_yaw is not None:
                    self.turned += wrap(pose[2] - self.last_yaw)
                self.last_yaw, out["yaw"] = pose[2], 0.3
                if abs(self.turned) >= 2 * math.pi:
                    self.levels.pop(0)
                    self.turned, self.last_yaw = 0.0, None
                    if not self.levels:
                        self.hold(pose, self.back, reason="3D scan complete")
        return out, "auto"
