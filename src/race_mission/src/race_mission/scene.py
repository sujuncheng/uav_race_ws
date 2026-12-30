"""Offline RGB-D and geometric cloud fixtures for the V9 race course.

Only the simulated sensor source imports this module. No labels, gate poses
or crossing events accompany the pixels or points.
"""
import math

import numpy as np

from . import arena


_PALETTE = {"red": (46, 43, 215), "blue": (217, 79, 36), "green": (74, 165, 19)}
_METAL = (114, 104, 92)


class Scene:
    """A fixed layout, level camera and synchronized optical-Z depth in metres."""

    def __init__(self, layout_name=None, seed=None, *, plan=None):
        self.plan = plan if plan is not None else arena.load(layout=layout_name, seed=seed)[0]
        self._gates, self._pillars = self.plan["gates"], self.plan["pillars"]
        self._K = np.array([[250., 0., 320.], [0., 250., 240.], [0., 0., 1.]])
        self._right = (np.arange(640, dtype=np.float32) - 320.) / 250.
        self._up = (240. - np.arange(480, dtype=np.float32)) / 250.
        self._cloud = self._make_cloud()

    def _make_cloud(self):
        # Same solid 0.20 × 0.20 × 1.80 m columns as the Gazebo model.
        points = []
        edge = np.linspace(-.10, .10, 5)
        levels = np.linspace(.05, 1.80, 36)
        for x, y in self._pillars:
            for a in (-.10, .10):
                points.extend((x + a, y + b, z) for b in edge for z in levels)
                points.extend((x + b, y + a, z) for b in edge[1:-1] for z in levels)
        for gate in self._gates:
            c, s = math.cos(gate["yaw"]), math.sin(gate["yaw"])
            for sign in (-1, 1):
                for h in np.arange(.02, gate["z"] - .36, .02):
                    points.append((gate["x"] - sign*.25*s, gate["y"] + sign*.25*c, h))
        # The camera measures the colored faces. Include slender uncolored
        # supports here to exercise the truss filter without semantic labels.
        cloud = np.asarray(points, dtype=np.float32)
        np.random.default_rng(27).shuffle(cloud)
        return cloud

    def cloud(self):
        """Return a copy of the idealized registered structural point cloud."""
        return self._cloud.copy()

    def render(self, t, pose):
        """Render rectified BGR8, 3x3 intrinsics and aligned float32 depth.

        The camera at the body origin looks along body +X. Body yaw is CCW
        about field +Z. The static scene does not depend on elapsed time.
        """
        x, y, z, yaw = map(float, pose)
        c, s = math.cos(yaw), math.sin(yaw)
        dx = c + s*self._right
        dy = s - c*self._right
        image = np.full((480, 640, 3), (230, 223, 217), np.uint8)
        depth = np.full((480, 640), np.inf, np.float32)
        # Floor tiles and pads only occupy pixels whose rays meet the net field.
        if z > .01:
            d = z / -self._up[241:, None]
            fx, fy = x + d*dx, y + d*dy
            floor = (fx >= 0) & (fy >= 0) & (fx <= 5) & (fy <= 5)
            depth[241:] = np.where(floor, d, np.inf)
            tile = ((fx + .2) % .6 < .008) | ((fy + .2) % .6 < .008)
            image[241:][floor] = (199, 194, 190)
            image[241:][floor & tile] = (156, 149, 140)
            for cx, cy, color in ((*self.plan["public"]["start"], _PALETTE["blue"]),
                                  (*self.plan["public"]["finish"], (29, 139, 227))):
                image[241:][floor & ((fx-cx)**2 + (fy-cy)**2 <= .16)] = color

        def face(cx, cy, cz, angle, offset, kind):
            # Depth along each image column follows analytically from the
            # ray/vertical-plane intersection. Reject out-of-frame columns first.
            nx, ny = math.cos(angle), math.sin(angle)
            longitudinal = (cx-x)*nx + (cy-y)*ny + offset
            lateral = (cy-y)*nx - (cx-x)*ny
            denominator = dx*nx + dy*ny
            d = np.divide(longitudinal, denominator, out=np.zeros_like(dx),
                          where=np.abs(denominator) > 1e-6)
            u = d*(dy*nx - dx*ny) - lateral
            width = .10 if kind == "truss" else .45
            cols = np.flatnonzero((d > .04) & (d < 8) & (np.abs(u) <= width))
            if not len(cols):
                return
            # Upper and lower spans remain unequally sized in oblique views.
            d, u = d[cols], u[cols]
            v = z - cz + self._up[:, None] * d
            in_front = depth[:, cols] > d
            if kind == "truss":
                metal = (v >= 0) & (v <= 1.8)
            else:
                width = np.maximum(np.abs(u), np.abs(v)) if kind == "blue" else np.hypot(v, u)
                frame = (width <= .45) & ((width >= .35) | ((kind == "green") & (v >= 0)))
                row, col = np.nonzero(in_front & frame)
                depth[row, cols[col]] = d[col]
                image[row, cols[col]] = _PALETTE[kind]
                if offset:
                    return
                metal = (np.abs(np.abs(u) - .25) < .014) & (v < -.24) & (v > -cz) & ~frame
            row, col = np.nonzero(in_front & metal)
            depth[row, cols[col]] = d[col]
            image[row, cols[col]] = _METAL

        for gate in self._gates:
            # Front, mid and back planes approximate the 60 mm band thickness.
            for offset in (-.03, 0., .03):
                face(gate["x"], gate["y"], gate["z"], gate["yaw"], offset, gate["kind"])
        for px, py in self._pillars:
            for angle in (0., math.pi/2):
                for offset in (-.10, .10):
                    face(px, py, 0., angle, offset, "truss")
        depth[~np.isfinite(depth)] = 0
        return image, self._K.copy(), depth
