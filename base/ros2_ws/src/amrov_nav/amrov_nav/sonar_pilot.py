"""Decides how the Ping360 should scan right now. It is a mechanical sonar: every ping waits for the sound to come back and the
head to step, so it only gets faster by looking at less (narrower sector), less far (shorter range) or more coarsely."""

LOOK_DEG = 120.0               # sector while travelling
CLOSE_M, CLOSE_RANGE = 2.0, 4.0
FULL_EVERY = 12.0              # s, while travelling: still look all round this often (map, things beside and behind)


def sweep_seconds(range_m, sector_deg, step_grad):
    return (sector_deg / 0.9 / step_grad) * (2.0 * range_m / 1500.0 + 0.009)


def auto_range(echoes, current, low=4.0, high=20.0):
    """echoes: ranges from recent all-round pings, None where nothing came back. Reaches further in open water, less in tight places."""
    if len(echoes) < 60:
        return current
    hits = sorted(r for r in echoes if r)
    if len(hits) < 0.2 * len(echoes):
        return min(high, round(current * 1.5))
    want = min(high, max(low, round(hits[int(0.95 * (len(hits) - 1))] * 1.3)))
    return float(want) if abs(want - current) >= 2 else current


def choose(travelling, bearing_deg, distance, nearest, map_range, full_due):
    """bearing_deg: next waypoint seen from the vehicle (+ = left); nearest: closest thing on the way (m) or None."""
    look = dict(sector_deg=LOOK_DEG, step_grad=2, center_deg=bearing_deg)
    if travelling and nearest is not None and nearest < CLOSE_M:
        return dict(look, range_m=CLOSE_RANGE, why="something close: quick short looks ahead")
    if travelling and not full_due:
        return dict(look, range_m=float(min(map_range, max(5.0, round(distance + 2.0)))), why="travelling: looking where it is going")
    return dict(sector_deg=360.0, step_grad=2, center_deg=0.0, range_m=float(map_range), why="looking all round")
