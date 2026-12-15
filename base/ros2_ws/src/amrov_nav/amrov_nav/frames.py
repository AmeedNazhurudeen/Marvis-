"""Frame conversions. ROS: odom/map = ENU (x east, y north, z up), body = FLU. ArduPilot: NED, body FRD."""
import math


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ned_to_enu(n, e, d):
    return e, n, -d


def yaw_ned_to_enu(yaw):
    return wrap(math.pi / 2 - yaw)


def world_to_body(dx, dy, yaw):
    """ENU world vector -> body (forward, left)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def body_to_world(fwd, left, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * fwd - s * left, s * fwd + c * left


def quat_from_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def yaw_from_quat(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
