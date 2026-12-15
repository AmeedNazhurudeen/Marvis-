import math
import numpy as np
from amrov_nav import planner
from amrov_nav.guidance import Guidance
from amrov_nav.map3d import VoxelMap


def pool(extra=()):
    """10 x 10 m, 4 m deep, 0.2 m cells: walls round the edge and a flat floor"""
    walls = {(i, j, k) for k in range(-20, 0) for i in range(-25, 25) for j in (-25, 24)}
    walls |= {(i, j, k) for k in range(-20, 0) for j in range(-25, 25) for i in (-25, 24)}
    return planner.Grid3D(0.2, walls | set(extra), {(i, j): -4.0 for i in range(-24, 24) for j in range(-24, 24)})


def test_open_water_is_a_straight_line():
    path, why = planner.plan(pool(), (0, 0, -1.5), (3, 2, -1.5))
    assert why == "" and path == [(3, 2, -1.5)]


def test_goes_over_a_low_wide_wall():
    low = {(10, j, k) for j in range(-25, 25) for k in range(-20, -10)}       # x = 2 m, from the floor up to 2 m depth
    g = pool(low)
    assert not planner.clear(g, [(0, 0, -3), (4, 0, -3)])
    path, _ = planner.plan(g, (0, 0, -3), (4, 0, -3))
    assert path[-1] == (4, 0, -3) and max(p[2] for p in path) > -1.9
    assert planner.clear(g, [(0, 0, -3)] + path)


def test_goes_round_a_tall_pillar():
    g = pool({(10, j, k) for j in range(-5, 5) for k in range(-20, 0)})
    path, _ = planner.plan(g, (0, 0, -1.5), (4, 0, -1.5))
    assert max(abs(p[1]) for p in path) > 1.3 and planner.clear(g, [(0, 0, -1.5)] + path)


def test_slices_at_two_depths_are_joined_into_one_obstacle():
    g = pool({(10, j, k) for j in range(-25, 25) for k in (-16, -13, -10)})
    assert not planner.clear(g, [(0, 0, -2.9), (4, 0, -2.9)])


def test_one_sonar_slice_of_a_low_block_is_not_driven_through_or_skimmed():
    block = {(i, j, -15) for i in range(8, 14) for j in range(-25, 25)}       # echoes at one depth only (z about -2.9 m)
    g = pool(block)
    path, _ = planner.plan(g, (0, 0, -3), (4, 0, -3))
    over = [p for a, b in zip([(0, 0, -3)] + path, path) for p in (np.array(a) + (np.array(b) - a) * f for f in np.linspace(0, 1, 50)) if 1.6 <= p[0] <= 2.8]
    assert over and min(p[2] for p in over) > -2.1                           # well above it, never underneath


def test_floor_and_outside_the_map():
    path, why = planner.plan(pool(), (0, 0, -1.5), (2, 0, -3.95))
    assert "nearest safe point" in why and path[-1][2] > -3.7
    assert planner.plan(pool(), (0, 0, -1.5), (9, 0, -1.5))[0] is None            # beyond a wall
    open_water = planner.Grid3D(0.2, [], {(i, j): -10.0 for i in range(-3, 3) for j in range(-3, 3)})
    assert planner.plan(open_water, (0, 0, -8), (12, 0, -8)) == ([(12, 0, -8)], "")
    from amrov_nav import dvl
    r = dvl.velocity_report(dict(type="velocity", velocity_valid=True, vx=0, vy=0, vz=0, time=100, altitude=float("inf")))
    assert r["altitude"] == -1.0


def test_guidance_changes_depth_along_a_3d_leg():
    gd, pose, depth = Guidance(), [0.0, 0.0, 0.0], 3.0
    gd.goto(tuple(pose), depth, 4, 0, path=[(4, 0, 1.0)])
    for _ in range(2000):
        axes, _ = gd.update(tuple(pose), (0, 0), depth, None)
        if gd.mode == "hold":
            break
        pose[0] += axes["surge"] * 0.02
        depth -= axes["heave"] * 0.02
    assert gd.reason == "goto complete" and abs(depth - 1.0) < 0.3 and abs(pose[0] - 4) < 0.4


def test_guidance_never_commands_below_the_floor_limit():
    gd = Guidance(); gd.goto((0, 0, 0), 2.0, 3, 0, path=[(3, 0, 9.0)])
    axes, _ = gd.update((3, 0, 0), (0, 0), 3.0, None, deepest=3.0)
    assert axes["heave"] == 0.0


def test_scan_visits_every_level_and_returns():
    gd, yaw, depth = Guidance(), 0.0, 1.0
    gd.scan((0, 0, 0), 1.0, [0.5, 1.5])
    seen = set()
    for _ in range(5000):
        axes, _ = gd.update((0, 0, yaw), (0, 0), depth, None)
        if gd.mode != "scan":
            break
        if axes["yaw"] > 0.25:
            seen.add(gd.depth_target)
        yaw += axes["yaw"] * 0.05
        depth -= axes["heave"] * 0.02
    assert gd.reason == "3D scan complete" and gd.depth_target == 1.0 and len(seen) >= 2


def test_map_needs_two_echoes_and_later_beams_erase_ghosts():
    m = VoxelMap()
    m.add_beam((0, 0), -1.1, (2.05, 0.05))
    assert m.solid() == []
    m.add_beam((0, 0), -1.1, None)
    m.add_beam((0, 0), -1.1, (2.05, 0.05))
    assert len(m.solid()) == 1 and (5, 0) in m.seen
    for _ in range(6):
        m.add_beam((0, 0), -1.1, (4.05, 0.05))                                 # sees straight through where the ghost was
    assert [c[0] for c in m.solid()] == [40]
    for _ in range(6):
        m.add_beam((0, 0), -2.5, (5.05, 0.05))                                 # a beam at another depth erases nothing here
    assert 40 in [c[0] for c in m.solid()]


def test_neighbouring_echoes_join_and_scan_depths_stack_into_one_column():
    m = VoxelMap()
    for z in (-1.1, -1.6, -2.1):
        for _ in range(2):
            m.add_beam((0, 0), z, None)
            m.add_beam((0, 0), z, (3.05, 0.05))
            m.add_beam((0, 0), z, (3.05, 0.35))
    cols = m.columns()
    assert {(c[0], c[1]) for c in cols} == {(30, 0), (30, 1), (30, 2), (30, 3)} and all(c[2] <= -11 and c[3] >= -6 for c in cols)
    grid = planner.Grid3D.from_dict(m.to_dict())
    assert not planner.clear(grid, [(2.0, 0.1, -1.5), (4.0, 0.1, -1.5)])


def test_camera_paints_only_what_it_sees():
    m = VoxelMap()
    for x in (2.05, 3.05, -2.05):
        m.odds[m.cell(x, 0.05, -1.1)] = 2.0
    red = np.zeros((360, 640, 3), np.uint8); red[:, :, 0] = 255
    assert m.colour((0.05, 0.05, -1.1), 0.0, red, math.radians(80)) == 1         # one is hidden behind, one is behind the camera
    colours = {c[0]: c[4:] for c in m.columns()}
    assert colours[20] == [255, 0, 0] and colours[30] == [-1, -1, -1]


def test_floor_is_recorded_and_published():
    m = VoxelMap(0.2)
    m.add_floor(1.0, 1.0, -4.0)
    assert m.to_dict()["floor"] and all(abs(f[2] + 4.0) < 0.01 for f in m.to_dict()["floor"])


def test_sonar_pilot_narrows_when_travelling_and_opens_up_when_not():
    from amrov_nav import sonar_pilot as sp
    travel = sp.choose(True, 40.0, 3.0, None, 10.0, False)
    close = sp.choose(True, 0.0, 3.0, 1.2, 10.0, True)
    idle = sp.choose(False, 0.0, 0.0, None, 10.0, False)
    assert travel["sector_deg"] == 120 and travel["center_deg"] == 40.0 and travel["range_m"] == 5.0
    assert close["range_m"] == 4.0 and close["sector_deg"] == 120 and idle["sector_deg"] == 360
    seconds = lambda p: sp.sweep_seconds(p["range_m"], p["sector_deg"], p["step_grad"])
    assert seconds(close) < seconds(travel) < seconds(idle) / 3
    assert sp.auto_range([8.0] * 100, 20.0) == 10.0 and sp.auto_range([None] * 100, 10.0) == 15.0 and sp.auto_range([], 10.0) == 10.0


def test_sector_sweep_is_centred_on_the_chosen_bearing():
    from amrov_nav import sonar
    center, angle, way, seen = sonar.head_angle(90.0), 0, 1, []
    for _ in range(200):
        angle, way = sonar.next_angle(angle, way, 2, 120.0, center)
        seen.append(math.degrees(sonar.bearing(angle)))
    assert 28 < min(seen) < 35 and 145 < max(seen) < 152


def test_guard_brakes_hand_driving_and_keeps_distance():
    from amrov_nav.guidance import guard
    ahead = dict(surge=0.5, sway=0.0, heave=0.0, yaw=0.0)
    assert guard(ahead, (0, 0, 0), [(3.0, 0.0)], True) == (ahead, False)
    assert 0 < guard(ahead, (0, 0, 0), [(1.2, 0.0)], True)[0]["surge"] < 0.5
    assert guard(ahead, (0, 0, 0), [(0.8, 0.0)], True)[0]["surge"] == 0.0
    assert guard(ahead, (0, 0, 0), [(0.45, 0.0)], True)[0]["surge"] < 0.0                     # too close: eases back
    assert guard(dict(ahead, surge=0.0), (0, 0, 0), [(0.0, 0.45)], False)[0]["sway"] < 0.0    # also while holding


def test_height_hold_follows_the_bottom_and_respects_the_depth_limit():
    gd = Guidance(); gd.hold((0, 0, 0), 3.0); gd.alt_target = 1.5
    gd.update((0, 0, 0), (0, 0), 3.0, None, altitude=5.0)
    assert gd.depth_target == 6.5                                               # bottom is 8 m: go down
    gd.update((0, 0, 0), (0, 0), 6.5, None, altitude=0.5)
    assert gd.depth_target == 5.5                                               # bottom rose: come up
    gd.max_depth = 45.0
    gd.update((0, 0, 0), (0, 0), 44.0, None, altitude=20.0)
    assert gd.depth_target == 45.0
    gd.set_depth(2.0)
    assert gd.alt_target is None


def test_mosaic_places_a_downward_picture_under_the_camera_and_lines_up_a_shifted_one():
    import cv2
    from amrov_nav.mosaic import Mosaic
    rng = np.random.default_rng(1)
    ground = cv2.GaussianBlur((rng.random((600, 600, 3)) * 255).astype(np.uint8), (5, 5), 1)     # 12 x 12 m of texture at 2 cm
    hfov, height = math.radians(80), 2.0
    def picture(x, y):                                                          # straight down, heading east
        half_w = height * math.tan(hfov / 2); half_h = half_w * 0.75
        px = lambda gx, gy: [300 + gx / 0.02, 300 - gy / 0.02]
        src = np.float32([px(x + half_h, y + half_w), px(x + half_h, y - half_w), px(x - half_h, y - half_w), px(x - half_h, y + half_w)])
        return cv2.warpPerspective(ground, cv2.getPerspectiveTransform(src, np.float32([(0, 0), (640, 0), (640, 480), (0, 480)])), (640, 480))
    m = Mosaic(0.02)
    assert m.add(picture(0, 0), hfov, (0, 0, -1.0), 0.0, math.pi / 2, -3.0)
    seen, weight = m.region(-25, -25, 50, 50)
    assert (weight > 0).all() and np.abs(seen.astype(int) - ground[275:325, 275:325]).mean() < 20
    assert m.add(picture(0.5, 0), hfov, (0.5 + 0.1, 0, -1.0), 0.0, math.pi / 2, -3.0)          # position estimate 10 cm off
    assert m.offset[0] < -1.5                                                    # pulled back toward the truth


def test_impossible_estimates_are_rejected():
    from amrov_nav.guidance import implausible
    assert implausible(0.4, 1.5, 0.05) == ""
    assert "speed" in implausible(5.0, 1.5, 0.0) and "depth" in implausible(0.1, -466.0, 0.0)
    assert "jumped" in implausible(0.1, 1.5, 8.0) and implausible(float("nan"), 1.0, 0.0)
