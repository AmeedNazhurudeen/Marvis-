import json, math
import pytest
from amrov_nav import dvl, frames, guidance as g, sonar, world


def test_frames():
    assert frames.ned_to_enu(1, 2, 3) == (2, 1, -3)
    assert frames.yaw_ned_to_enu(0) == pytest.approx(math.pi / 2)            # north
    assert frames.yaw_ned_to_enu(math.pi / 2) == pytest.approx(0)            # east
    f, l = frames.world_to_body(0, 1, 0)                                     # facing east, point north is on the left
    assert (f, l) == pytest.approx((0, 1))
    assert frames.body_to_world(f, l, 0) == pytest.approx((0, 1))
    assert frames.yaw_from_quat(*frames.quat_from_rpy(0, 0, 1.1)) == pytest.approx(1.1)


def test_dvl_protocol():
    line = json.dumps(dict(type="velocity", time=100, vx=0.5, vy=0.0, vz=0.1, fom=0.0, altitude=2.0, velocity_valid=True))
    reps, rest = dvl.parse_lines(line + "\nnot json\n" + line[:10])
    assert len(reps) == 1 and rest == line[:10]
    v = dvl.velocity_report(reps[0])
    assert v["valid"] and v["dt"] == 0.1 and v["confidence"] == 100
    assert dvl.position_delta(v) == pytest.approx((0.05, 0, 0.01))
    assert dvl.position_delta(v, 90) == pytest.approx((0, 0.05, 0.01), abs=1e-9)
    assert dvl.velocity_report({"type": "velocity", "vx": 1}) is None
    assert dvl.velocity_report(dict(reps[0], velocity_valid=False))["confidence"] == 0


def test_sonar_settings_and_echo():
    ticks = sonar.sample_period_ticks(10, 600)
    assert sonar.sample_range(599, ticks) == pytest.approx(10, rel=0.01)
    assert 5 <= sonar.transmit_duration_us(10) <= 500
    data = world.echo(4.0, 600, ticks)
    assert sonar.first_echo(data, ticks) == pytest.approx(4.0, abs=0.1)
    assert sonar.first_echo(bytes(600), ticks) is None


def test_bearing_convention():
    assert sonar.bearing(0) == 0
    assert sonar.bearing(100, clockwise=True) == pytest.approx(-math.pi / 2)   # quarter turn clockwise = to the right
    assert sonar.bearing(100, clockwise=False) == pytest.approx(math.pi / 2)


def test_deskew_removes_motion():
    """Vehicle drives toward a wall at x=5 while sweeping: corrected ranges must agree with the final pose."""
    sw = sonar.Sweep(); done = None; k = 0
    while done is None:
        pose = (0.01 * k, 0.0, 0.0)
        a = sonar.bearing((k * 2) % 400)
        r = (5 - pose[0]) / math.cos(a) if math.cos(a) > 0.7 else None
        done = sw.add(a, r, pose); k += 1
    ref = done[-1][2]
    pts = [sonar.hit_world(p, (0, 0), a, r) for a, r, p in done if r]
    for a, r in sonar.deskew(pts, ref):
        assert r * math.cos(a) == pytest.approx(5 - ref[0], abs=1e-6)
    ranges, inc = sonar.to_scan(sonar.deskew(pts, ref))
    assert len(ranges) == 200 and min(ranges) == pytest.approx(5 - ref[0], abs=0.01)


def test_lawnmower():
    pts = g.lawnmower(0, 0, 0, 4, 2, 1)
    assert pts[0] == pytest.approx((4, 0)) and pts[-1] == pytest.approx((4, 2)) and len(pts) == 5


def test_operator_overrides_and_pauses():
    gd = g.Guidance(); gd.goto((0, 0, 0), 1.0, 5, 0)
    out, src = gd.update((0, 0, 0), (0, 0), 1.0, dict(g.ZERO, sway=0.5))
    assert src == "operator" and out["sway"] == 0.5 and gd.paused
    assert gd.update((0, 0, 0), (0, 0), 1.0, dict(g.ZERO))[1] == "none"        # stays paused until resumed
    gd.resume()
    assert gd.update((0, 0, 0), (0, 0), 1.0, None)[0]["surge"] > 0.2


def test_depth_command_clears_ardusub_deadzone():
    gd = g.Guidance(); gd.hold((0, 0, 0), 1.0); gd.set_depth(2.0)
    assert gd.update((0, 0, 0), (0, 0), 1.0, None)[0]["heave"] < -0.2          # deeper = heave down, outside +-0.2
    assert gd.update((0, 0, 0), (0, 0), 1.95, None)[0]["heave"] == 0.0


def test_obstacle_stops_forward_motion():
    gd = g.Guidance(); gd.goto((0, 0, 0), 1.0, 5, 0)
    out, _ = gd.update((0, 0, 0), (0, 0), 1.0, None, points=[(0.75, 0.0)])
    assert gd.blocked and out["surge"] <= 0 and out["sway"] == 0
    out, _ = gd.update((0, 0, 0), (0, 0), 1.0, None, points=[(0.75, 2.0)])     # off the path
    assert not gd.blocked and out["surge"] > 0


def test_goal_reached_becomes_hold():
    gd = g.Guidance(); gd.goto((0, 0, 0), 1.0, 0.1, 0)
    gd.update((0, 0, 0), (0, 0), 1.0, None)
    assert gd.mode == "hold" and gd.reason == "goto complete"


def test_closed_loop_kinematic_goto_around_the_compass():
    for tx, ty in ((4, 0), (0, 4), (-3, -2)):
        gd = g.Guidance(); pose = [0.0, 0.0, 0.0]; vel = [0.0, 0.0]; gd.goto(tuple(pose), 1.0, tx, ty)
        for _ in range(1200):
            u, _ = gd.update(tuple(pose), tuple(vel), 1.0, None)
            vel = [vel[0] + (1.2 * u["surge"] - vel[0]) * 0.08, vel[1] + (1.2 * u["sway"] - vel[1]) * 0.08]
            pose[2] = frames.wrap(pose[2] + u["yaw"] * 0.05)
            dx, dy = frames.body_to_world(vel[0] * 0.05, vel[1] * 0.05, pose[2]); pose[0] += dx; pose[1] += dy
        assert math.hypot(pose[0] - tx, pose[1] - ty) < 0.5, (tx, ty, pose)


def test_world_geometry():
    assert world.raycast(0, 0, 0) == pytest.approx(6.0)
    assert world.raycast(-3, 0, math.pi / 2) == pytest.approx(3.05)           # pillar
    assert world.wall_distance(6.0, 0.0) == pytest.approx(0)
    assert world.camera_view(0, 0, 0, 1).shape == (180, 320, 3)
