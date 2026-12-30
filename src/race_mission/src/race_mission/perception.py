"""Field-frame race observations from onboard rectified color and range data.

All distances are metres. A gate's yaw is the east-facing horizontal normal
(modulo pi). The mission layer chooses its sign from the lane and route.
"""
from collections import deque
import math

import cv2
import numpy as np


_COUNTS = {"red": 3, "blue": 2, "green": 1, "pillar": 2}
_HUES = {"red": [(0, 10), (170, 179)], "green": [(36, 86)], "blue": [(95, 134)]}


def _colors(bgr, saturation, value):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    for kind, intervals in _HUES.items():
        mask = None
        for low, high in intervals:
            band = cv2.inRange(hsv, (low, saturation, value), (high, 255, 255))
            mask = band if mask is None else cv2.bitwise_or(mask, band)
        if cv2.countNonZero(mask) >= 100:
            yield kind, mask


def _project(xyz, K, transform, shape):
    # For a rigid pose R,t, rows of field points transform as (p - t) @ R.
    cam = (xyz - transform[:3, 3]) @ transform[:3, :3]
    pixels = cam @ K.T
    ij = np.rint(pixels[:, :2] / np.maximum(cam[:, 2:], .01)).astype(np.int32)
    x, y = ij.T
    valid = ((cam[:, 2] > .12) & (x >= 0) & (x < shape[1]) &
             (y >= 0) & (y < shape[0]))
    return x, y, valid


def _range_points(depth, cloud, K, transform, step):
    parts = []
    if depth is not None:
        z = np.asarray(depth)[::step, ::step]
        row, col = np.where((z > .12) & (z < 8.0))
        pixels = np.column_stack((col * step, row * step, np.ones(len(row))))
        rays = pixels @ (transform[:3, :3] @ np.linalg.inv(K)).T
        parts.append(rays * z[row, col, None] + transform[:3, 3])
    if cloud is not None:
        parts.append(np.asarray(cloud, dtype=float).reshape(-1, 3))
    if not parts:
        return np.empty((0, 3))
    points = np.vstack(parts)
    x, y, z = points.T
    return points[(x > .04) & (x < 4.96) & (y > .04) & (y < 4.96) &
                  (z > .07) & (z < 2.22)]


def _plane(points, rng):
    """RANSAC for a vertical plane. Never assume which side faces the camera."""
    if len(points) < 18:
        return None
    subset = points if len(points) < 1000 else points[rng.choice(len(points), 1000, False)]
    a = subset[rng.integers(len(subset), size=128), :2]
    b = subset[rng.integers(len(subset), size=128), :2]
    diff = b - a
    ok = (np.abs(diff[:, 1]) > .16) & (np.abs(diff[:, 0]) <= .74 * np.abs(diff[:, 1]))
    if not ok.any():
        return None
    # A horizontal unit normal points roughly east for every allowed yaw.
    normals = np.column_stack((diff[ok, 1], -diff[ok, 0]))
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    offsets = np.sum(a[ok] * normals, axis=1)
    residuals = np.abs(subset[:, :2] @ normals.T - offsets)
    best = np.argmax((residuals < .033).sum(axis=0))
    normal, offset = normals[best], offsets[best]
    for tolerance in (.040, .032):
        selected = np.abs(points[:, :2] @ normal - offset) < tolerance
        if selected.sum() < 18:
            return None
        xy = points[selected, :2]
        mean = xy.mean(axis=0)
        _, vectors = np.linalg.eigh((xy - mean).T @ (xy - mean))
        normal = vectors[:, 0]
        if normal[0] < 0:
            normal = -normal
        offset = np.median(xy @ normal)
    return selected, normal, offset


def _profile(kind, u, v):
    radius = np.maximum(np.abs(u), np.abs(v)) if kind == "blue" else np.hypot(u, v)
    colored = (radius >= .35) & (radius <= .45)
    if kind == "green":
        colored |= (v >= 0) & (radius < .35)
    return radius, colored


def _stencil(kind):
    v, u = np.mgrid[-50:51, -50:51] / 100.
    radius, colored = _profile(kind, u, v)
    # Ignore small edge errors but penalize measured points in the aperture.
    invalid = (radius > .47) | ((radius < .33) & ((kind != "green") | (v < -.02)))
    return np.where(colored, 1., np.where(invalid, -1., 0.)).astype(np.float32)


_STENCILS = {kind: _stencil(kind) for kind in _HUES}


def _centers(kind, points, normal):
    """Search a metric raster of the face for 900/700 mm gate profiles."""
    u = points[:, :2] @ np.array([-normal[1], normal[0]])
    first = math.floor(u.min() * 100) - 53
    last = math.ceil(u.max() * 100) + 53
    plane = np.zeros((165, last - first + 1), dtype=np.float32)
    # z is stored in ascending order, starting at 0.63 m.
    row = np.rint(points[:, 2] * 100).astype(int) - 63
    col = np.rint(u * 100).astype(int) - first
    plane[row, col] = 1.
    scores = cv2.matchTemplate(plane, _STENCILS[kind], cv2.TM_CCORR)
    for _ in range(_COUNTS[kind]):
        _, score, _, (i, j) = cv2.minMaxLoc(scores)
        if score < 14:
            break
        yield (i + first + 50) / 100., (j + 113) / 100.
        scores[:, max(0, i - 55):i + 56] = 0


def _appearance(kind, mask, center, normal, K, transform, min_px, depth=None):
    """Verify colored frame, opening and (for green) closed upper semicircle."""
    tangent = np.array([-normal[1], normal[0], 0.])
    v, u = np.mgrid[-25:26, -25:26].reshape(2, -1) * .02
    xyz = center + u[:, None] * tangent
    xyz[:, 2] += v
    x, y, visible = _project(xyz, K, transform, mask.shape)
    if not visible.any() or np.ptp(y[visible]) < min_px:
        return False
    # A nearer object (for example the green panel occluding a blue gate)
    # is unknown space for this candidate. Still require visibility of most
    # of both the band and the hole after removing these projected pixels.
    if depth is not None:
        measured_z = depth[y[visible], x[visible]]
        expected_z = (xyz[visible] - transform[:3, 3]) @ transform[:3, 2]
        visible[visible] = ~((measured_z > .12) & (measured_z + .075 < expected_z))
    measured = np.zeros_like(visible)
    measured[visible] = mask[y[visible], x[visible]] > 0
    r, _ = _profile(kind, u, v)
    ring = (r >= .378) & (r <= .422)
    hole = r <= .29
    if kind == "green":
        cover = hole & (v >= .05)
        if visible[cover].mean() < .45 or measured[cover & visible].mean() < .70:
            return False
        hole &= v <= -.05
    if visible[ring].mean() < .60 or visible[hole].mean() < .60:
        return False
    return measured[ring & visible].mean() >= .69 and measured[hole & visible].mean() <= .35


def _gates_3d(kind, mask, points, K, transform, min_px, face_offset, rng, depth):
    """Separate lateral gaps before fitting overlapping same-color planes."""
    if len(points) < 18:
        return
    # Otherwise two red hoops in adjacent lanes can jointly appear to support
    # a single oblique plane, biasing both yaw estimates towards the same angle.
    ordered = points[np.argsort(points[:, 1])]
    splits = np.flatnonzero(np.diff(ordered[:, 1]) > .18) + 1
    for cluster in np.split(ordered, splits):
        yield from _cluster_gates(kind, mask, cluster, K, transform, min_px, face_offset, rng, depth)


def _cluster_gates(kind, mask, points, K, transform, min_px, face_offset, rng, depth):
    for _ in range(2 * _COUNTS[kind] + 1):
        fit = _plane(points, rng)
        if fit is None:
            break
        selected, normal, offset = fit
        face, points = points[selected], points[~selected]
        yaw = math.atan2(normal[1], normal[0])
        if abs(yaw) > math.radians(34) or np.ptp(face[:, 2]) < .42:
            continue
        tangent = np.array([-normal[1], normal[0]])
        side = np.sign(offset - transform[:2, 3] @ normal)
        for u, z in _centers(kind, face, normal):
            xy = normal * offset + tangent * u
            if not 1.15 <= z <= 1.75 or not np.all((xy > .08) & (xy < 4.92)):
                continue
            if not _appearance(kind, mask, np.r_[xy, z], normal, K, transform, min_px, depth):
                continue
            xy += side * face_offset * normal
            yield np.r_[xy, np.clip(z, 1.2, 1.7), np.clip(yaw, -np.pi / 6, np.pi / 6)]


def _pillars(points, origin):
    """Find 20 cm truss footprints with vertical support across height bands."""
    low = points[points[:, 2] < .72, :2]
    if len(low) < 6:
        return
    # Separate thin gate supports (about half a metre apart) and fence lines.
    indices = np.floor(low * 40).astype(int)
    image = np.zeros((200, 200), dtype=np.uint8)
    image[indices[:, 1], indices[:, 0]] = 1
    labels = cv2.connectedComponents(cv2.dilate(image, np.ones((9, 9), np.uint8)))[1]
    groups = labels[indices[:, 1], indices[:, 0]]
    for group in np.unique(groups):
        footprint = low[groups == group]
        if len(footprint) < 6:
            continue
        bottom, top = np.percentile(footprint, [2, 98], axis=0)
        span = top - bottom
        if not .135 <= span.max() <= .34 or np.linalg.norm(span) > .43:
            continue
        middle = (bottom + top) / 2
        # One visible planar side requires a half-width correction.
        middle += (span < .055) * .10 * np.sign(middle - origin[:2])
        local = np.abs(points[:, :2] - middle).max(axis=1) < .165
        z = points[local, 2]
        if len(z) < 12 or z.max() < 1.22 or np.unique((z / .16).astype(int)).size < 5:
            continue
        yield middle


def _gates_mono(kind, mask, K, transform, min_px, face_offset):
    """Opt-in contour fit with known vertical geometry. Ambiguous at low resolution."""
    contours, tree = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_NONE)[-2:]
    if tree is None:
        return
    height, width = mask.shape
    # For each horizontal normal, intersect rays at unit plane distance.
    angles = np.deg2rad(np.arange(-30., 31.))
    normals = np.column_stack((np.cos(angles), np.sin(angles)))
    tangents = np.column_stack((-np.sin(angles), np.cos(angles)))
    for index, contour in enumerate(contours):
        child = tree[0, index, 2]
        x, y, w, h = cv2.boundingRect(contour)
        if (child < 0 or h < min_px or w < min_px * .55 or min(x, y) < 2 or
                x + w >= width - 2 or y + h >= height - 2):
            continue
        # Choose the largest enclosed hole, ignoring small surface noise.
        children = np.where(tree[0, :, 3] == index)[0]
        inner = max((contours[c] for c in children), key=cv2.contourArea)
        if cv2.contourArea(inner) < .13 * cv2.contourArea(contour):
            continue
        outer = contour[::max(1, len(contour) // 120), 0]
        hole = inner[::max(1, len(inner) // 100), 0]
        pixels = np.vstack((outer, hole))
        rays = np.c_[pixels, np.ones(len(pixels))] @ (transform[:3, :3] @ np.linalg.inv(K)).T
        distance = normals @ rays[:, :2].T
        valid = (distance.min(axis=1) > .15) | (distance.max(axis=1) < -.15)
        if not valid.any():
            continue
        distance = distance[valid]
        u = tangents[valid] @ rays[:, :2].T / distance
        v = rays[:, 2] / distance
        cu = (u.max(axis=1) + u.min(axis=1)) / 2.
        cv = (v.max(axis=1) + v.min(axis=1)) / 2.
        u, v = u - cu[:, None], v - cv[:, None]
        radius, _ = _profile(kind, u, v)
        scale = .45 / np.maximum(.001, np.median(radius[:, :len(outer)], axis=1))
        scale *= np.sign(distance[:, 0])
        error = np.abs(radius * np.abs(scale[:, None]) - .45)
        inner_r = radius[:, len(outer):] * np.abs(scale[:, None])
        boundary = np.abs(inner_r - .35)
        if kind == "green":
            boundary = np.minimum(boundary, np.abs(v[:, len(outer):] * scale[:, None]))
        error[:, len(outer):] = boundary
        best = error.mean(axis=1).argmin()
        if error[best].mean() > .023:
            continue
        normal = normals[valid][best]
        point = np.r_[normal + cu[best] * tangents[valid][best], cv[best]]
        center = transform[:3, 3] + scale[best] * point
        if (not 1.15 <= center[2] <= 1.75 or not np.all((center[:2] > .08) & (center[:2] < 4.92))
                or not _appearance(kind, mask, center, normal, K, transform, min_px)):
            continue
        center[:2] += np.sign(scale[best]) * face_offset * normal
        center[2] = np.clip(center[2], 1.2, 1.7)
        yield np.r_[center, angles[valid][best]]


class _Track:
    def __init__(self, kind, now, observation, min_hits):
        self.kind = kind
        self.history = deque([observation], maxlen=max(9, min_hits))
        self.estimate = observation
        self.last = now
        self.confirmed = min_hits == 1

    def accept(self, now, observation, min_hits):
        if now == self.last:
            return
        if self.confirmed and (np.linalg.norm(self.estimate[:3] - observation[:3]) > .13 or
                               (self.kind != "pillar" and abs(self.estimate[3] - observation[3]) > .24)):
            return
        self.last = now
        self.history.append(observation)
        self.estimate = np.median(self.history, axis=0)
        if len(self.history) >= min_hits:
            deviations = np.abs(np.asarray(self.history) - self.estimate)
            limits = [.08, .08] if self.kind == "pillar" else [.075, .075, .06, .16]
            self.confirmed |= int(np.all(deviations <= limits, axis=1).sum()) >= min_hits


class Perception:
    """One static course per instance. update() accepts distinct sample timestamps."""

    def __init__(self, config):
        self.min_hits = int(config.get("confirm_frames", 3))
        self.min_px = int(config.get("min_gate_px", 40))
        self.allow_mono = bool(config.get("allow_monocular", False))
        self.min_s = int(config.get("hsv_min_s", 85))
        self.min_v = int(config.get("hsv_min_v", 50))
        self.stride = int(config.get("depth_stride", 3))
        self.offset = float(config.get("face_offset", .03))
        if (self.min_hits < 1 or self.stride < 1 or self.min_px < 1 or not 0 <= self.offset <= .03
                or not 0 <= self.min_s <= 255 or not 0 <= self.min_v <= 255):
            raise ValueError("invalid race perception parameters")
        self._tracks = []
        self._now = None
        self._rng = np.random.default_rng(1701)

    def _observe(self, now, kind, measurement):
        for track in self._tracks:
            if track.kind == kind and np.linalg.norm(track.estimate[:2] - measurement[:2]) < .30:
                track.accept(now, measurement, self.min_hits)
                return
        self._tracks.append(_Track(kind, now, measurement, self.min_hits))

    def _snapshot(self):
        gates, pillars = [], []
        counts = dict.fromkeys(_COUNTS, 0)
        for track in self._tracks:
            if not track.confirmed or counts[track.kind] >= _COUNTS[track.kind]:
                continue
            if track.kind == "pillar":
                pillars.append(tuple(map(float, track.estimate)))
            else:
                x, y, z, yaw = map(float, track.estimate)
                if any(math.hypot(g["x"] - x, g["y"] - y) < .30 for g in gates):
                    continue
                gates.append(dict(kind=track.kind, x=x, y=y, z=z, yaw=yaw))
            counts[track.kind] += 1
        return gates, pillars

    def update(self, now, bgr, K, field_from_camera, depth=None, cloud=None):
        """Return confirmed gates and pillars in the southwest-origin field.

        K is the intrinsic matrix for a rectified BGR image. Depth is aligned
        optical Z in metres. Cloud rows are registered XYZ field points.
        """
        now = float(now)
        K = np.asarray(K, dtype=float).reshape(3, 3)
        pose = np.asarray(field_from_camera, dtype=float).reshape(4, 4)
        if (not math.isfinite(now) or not np.isfinite(K).all() or not np.isfinite(pose).all()
                or K[0, 0] <= 0 or K[1, 1] <= 0):
            raise ValueError("invalid time or camera calibration")
        if depth is not None and np.shape(depth) != bgr.shape[:2]:
            raise ValueError("depth must be aligned with the rectified BGR image")
        if self._now is not None and now < self._now:
            self._tracks.clear()
            self._rng = np.random.default_rng(1701)
        if self._now == now:
            return self._snapshot()
        self._now = now
        self._tracks = [t for t in self._tracks if t.confirmed or now - t.last <= 1.5]
        points = _range_points(depth, cloud, K, pose, self.stride)
        for pillar in _pillars(points, pose[:3, 3]):
            self._observe(now, "pillar", pillar)
        above = points[points[:, 2] >= .66]
        x, y, valid = _project(above, K, pose, bgr.shape)
        x, y, above = x[valid], y[valid], above[valid]
        for kind, mask in _colors(bgr, self.min_s, self.min_v):
            if self.allow_mono and depth is None and cloud is None:
                observations = _gates_mono(kind, mask, K, pose, self.min_px, self.offset)
            else:
                observations = _gates_3d(kind, mask, above[mask[y, x] > 0], K, pose,
                                         self.min_px, self.offset, self._rng, depth)
            for gate in observations:
                self._observe(now, kind, gate)
        return self._snapshot()
