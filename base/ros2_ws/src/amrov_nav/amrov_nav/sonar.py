"""Ping360 processing: transmit settings, echo extraction, motion correction of a slow mechanical sweep, laser-scan binning."""
import math
from .frames import wrap, body_to_world, world_to_body

GRAD = 2 * math.pi / 400
TICK = 25e-9                      # Ping360 sample_period unit


def sample_period_ticks(range_m, n_samples=600, c=1500.0):
    return max(80, int(round(2 * range_m / (c * n_samples * TICK))))


def transmit_duration_us(range_m, c=1500.0):
    return int(min(500, max(5, round(8000.0 * range_m / c))))


def sample_range(i, ticks, c=1500.0):
    return (i + 0.5) * ticks * TICK * c / 2


def bearing(head_grad, clockwise=True, offset_deg=0.0):
    """Head angle (gradians) -> bearing in the vehicle frame (rad, 0 = forward, counter-clockwise positive).
    `clockwise`/`offset_deg` depend on how the sonar is mounted: CHECK ON THE BENCH."""
    a = head_grad * GRAD
    return wrap((-a if clockwise else a) + math.radians(offset_deg))


def head_angle(bearing_deg, clockwise=True, offset_deg=0.0):
    """Bearing in the vehicle frame (deg, + = left) -> head angle in gradians. Inverse of bearing()."""
    a = wrap(math.radians(bearing_deg - offset_deg))
    return int(round((-a if clockwise else a) / GRAD)) % 400


def next_angle(angle, direction, step, sector_deg, center):
    """The head angle to ping next: round and round, or back and forth over a sector around `center` (gradians)."""
    if sector_deg >= 359:
        return (angle + step) % 400, direction
    half = int(sector_deg / 0.9 / 2)
    rel = (angle - center + 200) % 400 - 200 + direction * step
    if abs(rel) >= half:
        direction, rel = (-1 if rel > 0 else 1), max(-half, min(half, rel))
    return (center + rel) % 400, direction


def first_echo(intensities, ticks, c=1500.0, min_range=0.35, threshold=90):
    """Range of the first strong return beyond the blanking distance (local peak), or None."""
    n = len(intensities)
    for i in range(n):
        if sample_range(i, ticks, c) < min_range or intensities[i] < threshold:
            continue
        j = max(range(i, min(n, i + 8)), key=lambda k: intensities[k])
        return sample_range(j, ticks, c)
    return None


def hit_world(pose, mount, ang, rng):
    """World point of an echo. pose=(x,y,yaw); mount=(forward,left) of the sonar from the vehicle centre."""
    fwd, left = mount[0] + rng * math.cos(ang), mount[1] + rng * math.sin(ang)
    dx, dy = body_to_world(fwd, left, pose[2])
    return pose[0] + dx, pose[1] + dy


def deskew(points, ref_pose):
    """World points -> (bearing, range) seen from ref_pose. This removes the vehicle's motion during the sweep."""
    out = []
    for px, py in points:
        f, l = world_to_body(px - ref_pose[0], py - ref_pose[1], ref_pose[2])
        out.append((math.atan2(l, f), math.hypot(f, l)))
    return out


def to_scan(polar, n_bins=200):
    """Bin (bearing, range) into LaserScan arrays: angle_min=-pi, increment=2*pi/n_bins, nearest return per bin."""
    inc = 2 * math.pi / n_bins
    ranges = [float("inf")] * n_bins
    for a, r in polar:
        k = int(round((a + math.pi) / inc)) % n_bins
        ranges[k] = min(ranges[k], r)
    return ranges, inc


class Sweep:
    """Collects beams until the head has covered the sector once."""

    def __init__(self):
        self.beams, self.covered, self.last = [], 0.0, None

    def add(self, beam_bearing, rng, pose, sector_rad=2 * math.pi):
        """beam: bearing (rad), range or None, vehicle pose at the ping. Returns the finished list of beams, or None."""
        if self.last is not None:
            self.covered += abs(wrap(beam_bearing - self.last))
        self.last = beam_bearing
        self.beams.append((beam_bearing, rng, pose))
        if self.covered >= sector_rad - 0.05:
            done, self.beams, self.covered = self.beams, [], 0.0
            return done
        return None
