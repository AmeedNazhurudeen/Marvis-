import math
import pytest
from marvis import survey


def covered(plan):
    """every cell centre of the area lies within half a picture width of some lane"""
    p, o = plan["params"], plan["origin"]
    half = survey.footprint(p["height"])[0] / 2
    a = math.radians(90 - p["heading"])
    lanes = sorted({round(-math.sin(a) * (x - o[0]) + math.cos(a) * (y - o[1]), 2) for x, y in plan["waypoints"]})
    return all(min(abs(c - l) for l in lanes) <= half + 0.01 for c in [k * 0.1 for k in range(int(p["width"] * 10) + 1)])


@pytest.mark.parametrize("width,height", [(8, 0.8), (100, 0.8), (100, 2.0), (1, 0.5), (7.3, 1.5)])
def test_lanes_cover_the_width(width, height):
    assert covered(survey.plan(dict(width=width, length=10, height=height)))


def test_hundred_metres_square():
    e = survey.plan(dict(width=100, length=100, height=0.8))["estimate"]
    assert e["path_m"] > 12000 and e["dives"] > 10 and e["drift_m"] > 100
    higher = survey.plan(dict(width=100, length=100, height=2.0))["estimate"]
    assert higher["path_m"] < e["path_m"] / 2


def test_heading_and_origin():
    plan = survey.plan(dict(width=4, length=6, heading=0), origin=(10, 5))          # lanes run north, area lies to the west
    assert plan["waypoints"][1][1] > plan["waypoints"][0][1]
    assert plan["corners"][2] == pytest.approx([6, 11], abs=1e-6)


def test_settings_are_bounded():
    p = survey.clean(dict(width=1e9, height=-3, speed=50, mode="nonsense"))
    assert p["width"] == 500 and p["height"] == 0.5 and p["speed"] == 0.7 and p["mode"] == "height"
    with pytest.raises(ValueError):
        survey.clean(dict(width=float("nan")))


def test_cells_stats_and_correction():
    c = survey.Cells()
    keys = list(c.inside([(0, 0), (1, 0), (1, 1), (0, 1)]))
    assert len(keys) == 16
    c.add(keys[0], "healthy", 0.9, 0.5)
    c.add(keys[1], "bleached", 0.6, 0.5)
    c.add(keys[2], "sand", 0.9, 0.5)
    c.add(keys[0], "sand", 0.9, 0.2)                   # a worse view on the same visit does not overwrite
    s = c.stats()
    assert (s["healthy"], s["bleached"], s["sand"], s["unsure"]) == (1, 1, 1, 1)
    assert c.correct(keys[1], "healthy") and not c.add(keys[1], "sand", 0.99, 0.99)
    assert survey.Cells.load(c.dump()).stats() == c.stats()
    square = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert c.covered(square, 1) == (3, 0, 16)
    assert c.add(keys[0], "bleached", 0.9, 0.1, visit=2)                # a later visit looks again
    assert c.data[keys[0]]["first"] == 1 and c.covered(square, 2) == (1, 3, 16)
