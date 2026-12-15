"""Live photo map of the bottom ("photomosaic"). Each picture is laid flat on the bottom using the vehicle's position, heading and
DVL height, then nudged to line up with what is already there by matching ORB features (OpenCV). Where pictures overlap the best
view of each spot wins (no averaging, so it stays sharp). x east, y north, metres."""
import math
import cv2
import numpy as np

TILE = 128                                   # pixels per tile side


class Mosaic:
    def __init__(self, res=0.02):
        self.res = res                       # metres per pixel
        self.clear()

    def clear(self):
        self.tiles, self.dirty, self.offset = {}, set(), np.zeros(2)          # offset: position correction found by matching (pixels)

    def footprint(self, size, hfov, camera, yaw, pitch, floor_z, min_down=0.3, max_reach=8.0):
        """Image corners that can be placed on the bottom, and where they land (x, y). pitch: camera tilt below level (rad)."""
        w, h = size
        focal = (w / 2) / math.tan(hfov / 2)
        s, c = math.sin(pitch), math.cos(pitch)
        top = 0.0 if c < 1e-6 else max(0.0, h / 2 + (min_down - s) * focal / c)   # rows above this look too close to the horizon
        height = camera[2] - floor_z
        if top > h - 20 or height <= 0:
            return None
        forward = np.array([c * math.cos(yaw), c * math.sin(yaw), -s])
        right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
        down = np.array([-s * math.cos(yaw), -s * math.sin(yaw), -c])
        pixels = np.array([(0, top), (w, top), (w, h), (0, h)], np.float32)
        ground = []
        for u, v in pixels:
            ray = forward + right * (u - w / 2) / focal + down * (v - h / 2) / focal
            if ray[2] > -0.1:
                return None
            point = np.array(camera) + ray * (height / -ray[2])
            if math.hypot(point[0] - camera[0], point[1] - camera[1]) > max_reach:
                return None
            ground.append(point[:2])
        return pixels, np.array(ground)

    def region(self, x0, y0, w, h):
        """what is already mapped in the pixel rectangle (x right = east, y down = south)"""
        img, weight = np.zeros((h, w, 3), np.uint8), np.zeros((h, w), np.float32)
        for (ti, tj), (ox, oy, tw, th) in self.overlaps(x0, y0, w, h):
            if (ti, tj) in self.tiles:
                t_img, t_w = self.tiles[(ti, tj)]
                img[oy:oy + th, ox:ox + tw] = t_img[y0 + oy - tj * TILE:y0 + oy - tj * TILE + th, x0 + ox - ti * TILE:x0 + ox - ti * TILE + tw]
                weight[oy:oy + th, ox:ox + tw] = t_w[y0 + oy - tj * TILE:y0 + oy - tj * TILE + th, x0 + ox - ti * TILE:x0 + ox - ti * TILE + tw]
        return img, weight

    def overlaps(self, x0, y0, w, h):
        for ti in range(x0 // TILE, (x0 + w - 1) // TILE + 1):
            for tj in range(y0 // TILE, (y0 + h - 1) // TILE + 1):
                ox, oy = max(0, ti * TILE - x0), max(0, tj * TILE - y0)
                yield (ti, tj), (ox, oy, min(w, (ti + 1) * TILE - x0) - ox, min(h, (tj + 1) * TILE - y0) - oy)

    def align(self, new, new_mask, old, old_mask):
        """2x3 transform (rotation + shift, pixels) that moves the new patch onto the old one, or None if unsure."""
        both = cv2.erode((new_mask & old_mask).astype(np.uint8) * 255, np.ones((5, 5), np.uint8))
        if np.count_nonzero(both) < max(2000, 0.12 * np.count_nonzero(new_mask)):
            return None
        orb = cv2.ORB_create(600, fastThreshold=10)
        ka, da = orb.detectAndCompute(cv2.cvtColor(new, cv2.COLOR_BGR2GRAY), both)
        kb, db = orb.detectAndCompute(cv2.cvtColor(old, cv2.COLOR_BGR2GRAY), both)
        if da is None or db is None:
            return None
        matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(da, db)
        if len(matches) < 20:
            return None
        a = np.float32([ka[m.queryIdx].pt for m in matches])
        b = np.float32([kb[m.trainIdx].pt for m in matches])
        near = np.linalg.norm(a - b, axis=1) < 0.5 / self.res               # position is already roughly right
        if near.sum() < 16:
            return None
        M, inliers = cv2.estimateAffinePartial2D(a[near], b[near], method=cv2.RANSAC, ransacReprojThreshold=3.0)
        if M is None or inliers.sum() < 16:
            return None
        angle, scale = math.degrees(math.atan2(M[1, 0], M[0, 0])), math.hypot(M[0, 0], M[1, 0])
        centre = np.array([new.shape[1] / 2, new.shape[0] / 2])
        shift = M[:, :2] @ centre + M[:, 2] - centre
        if abs(angle) > 6 or abs(scale - 1) > 0.08 or np.linalg.norm(shift) > 0.4 / self.res:
            return None
        return M

    def add(self, image, hfov, camera, yaw, pitch, floor_z):
        """image: BGR. Returns True if it was stitched in."""
        h, w = image.shape[:2]
        foot = self.footprint((w, h), hfov, camera, yaw, pitch, floor_z)
        if foot is None:
            return False
        pixels, ground = foot
        px = np.stack([ground[:, 0] / self.res, -ground[:, 1] / self.res], axis=1) + self.offset
        x0, y0 = np.floor(px.min(axis=0)).astype(int)
        bw, bh = (np.ceil(px.max(axis=0)).astype(int) - (x0, y0))
        if not (8 <= bw <= 1500 and 8 <= bh <= 1500):
            return False
        H = cv2.getPerspectiveTransform(pixels, np.float32(px - (x0, y0)))
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        quality = 1.0 - 0.9 * np.maximum(np.abs(xx - w / 2) / (w / 2), np.abs(yy - h / 2) / (h / 2))    # image centre is best
        quality[:int(pixels[0][1])] = 0.0
        quality /= max(0.5, camera[2] - floor_z)                                                    # closer is sharper
        warp = lambda T: (cv2.warpPerspective(image, T, (int(bw), int(bh))), cv2.warpPerspective(quality, T, (int(bw), int(bh))))
        patch, weight = warp(H)
        old, old_w = self.region(int(x0), int(y0), int(bw), int(bh))
        M = self.align(patch, weight > 0, old, old_w > 0)
        if M is not None:
            centre = np.array([bw / 2, bh / 2])
            shift = M[:, :2] @ centre + M[:, 2] - centre
            self.offset = np.clip(self.offset + 0.5 * shift, -1.0 / self.res, 1.0 / self.res)        # carry it to the next pictures
            patch, weight = warp(np.vstack([M, [0, 0, 1]]) @ H)
        for key, (ox, oy, tw, th) in self.overlaps(int(x0), int(y0), int(bw), int(bh)):
            ti, tj = key
            tile = self.tiles.get(key)
            if tile is None:
                if not np.any(weight[oy:oy + th, ox:ox + tw] > 0):
                    continue
                tile = self.tiles[key] = (np.zeros((TILE, TILE, 3), np.uint8), np.zeros((TILE, TILE), np.float32))
            sx, sy = x0 + ox - ti * TILE, y0 + oy - tj * TILE
            w_new, w_old = weight[oy:oy + th, ox:ox + tw], tile[1][sy:sy + th, sx:sx + tw]
            better = w_new > w_old * 0.95                           # a slightly older view gives way: the map stays current
            better &= w_new > 0
            if better.any():
                tile[0][sy:sy + th, sx:sx + tw][better] = patch[oy:oy + th, ox:ox + tw][better]
                w_old[better] = w_new[better]
                self.dirty.add(key)
        return True

    def png(self, key):
        img, weight = self.tiles[key]
        return cv2.imencode(".png", np.dstack([img, np.where(weight > 0, 255, 0).astype(np.uint8)]))[1].tobytes()


def compose(tiles):
    """one picture from {(ti, tj): BGRA tile}, north up"""
    if not tiles:
        return None
    lo = [min(k[a] for k in tiles) for a in (0, 1)]
    hi = [max(k[a] for k in tiles) for a in (0, 1)]
    out = np.zeros(((hi[1] - lo[1] + 1) * TILE, (hi[0] - lo[0] + 1) * TILE, 4), np.uint8)
    for (ti, tj), t in tiles.items():
        out[(tj - lo[1]) * TILE:(tj - lo[1] + 1) * TILE, (ti - lo[0]) * TILE:(ti - lo[0] + 1) * TILE] = t
    return out
