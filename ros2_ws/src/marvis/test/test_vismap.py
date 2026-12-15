import math
import numpy as np
import pytest
from marvis import vismap

cv2 = pytest.importorskip("cv2")
PX = 0.002                       # metres per pixel of the test seabed


def seabed():
    rng = np.random.default_rng(3)
    img = (150 + 40 * rng.random((1500, 1500))).astype(np.uint8)
    for _ in range(900):
        cv2.circle(img, (int(rng.integers(1500)), int(rng.integers(1500))), int(rng.integers(4, 40)), int(rng.integers(30, 230)), -1)
    return cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0), cv2.COLOR_GRAY2BGR)


def picture(floor, x, y, turn_deg=0.0):
    """640 x 480 view centred on (x, y) metres, and where its features are when the position is believed to be (bx, by)"""
    move = cv2.getRotationMatrix2D((x / PX, y / PX), turn_deg, 1.0)
    move[0, 2] += 320 - x / PX
    move[1, 2] += 240 - y / PX
    return cv2.warpAffine(floor, move, (640, 480))


def look(img, bx, by):
    pixels, desc = vismap.describe(img)
    return (bx, by), (pixels - (320, 240)) * PX + (bx, by), desc


def test_drift_is_measured_and_stored(tmp_path):
    floor = seabed()
    memory = vismap.Memory()
    c, g, d = look(picture(floor, 1.0, 1.0), 1.0, 1.0)
    memory.add(1, 0.0, c, g, d)
    # the vehicle is really at (1.2, 1.1) but believes it is at (1.6, 0.8): it has drifted
    c, g, d = look(picture(floor, 1.2, 1.1, 5.0), 1.6, 0.8)
    found = memory.locate(c, g, d, 2.0, visit=1, t=100.0)
    assert found and found["dx"] == pytest.approx(-0.4, abs=0.04) and found["dy"] == pytest.approx(0.3, abs=0.04)
    assert memory.locate(c, g, d, 2.0, visit=1, t=5.0) is None                        # too fresh to prove anything
    assert memory.locate(c, g, d, 2.0, visit=1, t=100.0, earlier_visits_only=True) is None
    path = str(tmp_path / vismap.FILE)
    memory.save(path)
    again = vismap.Memory.load(path)
    assert again.locate(c, g, d, 2.0, visit=2, t=0.0, earlier_visits_only=True)["visit"] == 1


def test_other_ground_is_not_recognised():
    floor = seabed()
    memory = vismap.Memory()
    memory.add(1, 0.0, *look(picture(floor, 0.8, 0.8), 0.8, 0.8))
    c, g, d = look(picture(floor, 2.4, 2.3), 0.8, 0.8)
    assert memory.locate(c, g, d, 3.0, visit=2, t=100.0) is None


def test_gps_round_trip():
    origin = (8.5, 79.5)
    e, n = vismap.to_enu(origin, *vismap.to_gps(origin, 12.0, -7.0))
    assert math.hypot(e - 12.0, n + 7.0) < 1e-6
