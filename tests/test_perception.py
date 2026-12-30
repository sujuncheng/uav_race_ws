"""Independent ray/plane image fixtures, no ROS or models required."""
import math
import unittest

import cv2
import numpy as np

from race_mission.perception import Perception


K = np.array([[372., 0., 320.], [0., 372., 240.], [0., 0., 1.]])
BGR = {"red": (42, 43, 210), "green": (65, 185, 43), "blue": (220, 75, 35)}


def camera(position=(.55, 1., 1.43), heading=0., roll=.04):
    c, s = np.cos(heading), np.sin(heading)
    r, t = np.cos(roll), np.sin(roll)
    pose = np.eye(4)
    pose[:3, :3] = np.array([[s, 0., c], [-c, 0., s], [0., -1., 0.]]) @ np.array(
        [[r, -t, 0.], [t, r, 0.], [0., 0., 1.]])
    pose[:3, 3] = position
    return pose


def scene(pose, gates, noise=0., green_panel=True):
    """Z-buffer the visible 60 mm thick gate's near face, including a real aperture."""
    row, col = np.mgrid[0:480, 0:640]
    rays = np.dstack(((col - 320.) / 372., (row - 240.) / 372., np.ones_like(row)))
    rays = rays @ pose[:3, :3].T
    origin = pose[:3, 3]
    rgb = np.full((480, 640, 3), 205, np.uint8)
    depth = np.full((480, 640), np.inf, np.float32)
    for kind, x, y, z, angle in gates:
        n = np.array([math.cos(angle), math.sin(angle), 0.])
        delta = np.array([x, y, z]) - origin
        d = delta @ n
        ray_z = (d - .03 * np.sign(d)) / (rays @ n)
        relative = ray_z[:, :, None] * rays - delta
        u = relative @ np.array([-n[1], n[0], 0.])
        v = relative[:, :, 2]
        if kind == "blue":
            radius = np.maximum(np.abs(u), np.abs(v))
        else:
            radius = np.sqrt(u * u + v * v)
        valid = (ray_z > 0.) & (ray_z < depth) & (radius <= .45)
        if kind == "green" and green_panel:
            valid &= (radius >= .35) | (v >= 0)
        else:
            valid &= radius >= .35
        rgb[valid] = BGR[kind]
        depth[valid] = ray_z[valid]
    depth[~np.isfinite(depth)] = 0
    if noise:
        rng = np.random.default_rng(12)
        rgb = np.clip(rgb + rng.normal(0, 7, rgb.shape), 0, 255).astype(np.uint8)
        depth += rng.normal(0, noise, depth.shape)
        random = rng.random(depth.shape)
        depth[random < .15] = np.nan
        depth[(random >= .15) & (random < .20)] = 3.1
    return cv2.GaussianBlur(rgb, (3, 3), .6), depth, rays


def truss(x, y):
    z = np.arange(.1, 1.81, .025)
    vertices = [(x + a, y + b, h) for h in z for a in (-.1, .1) for b in (-.1, .1)]
    return np.array(vertices)


class PerceptionTest(unittest.TestCase):
    def assertGate(self, actual, expected, tolerance=.04, yaw_tolerance=.06):
        kind, x, y, z, yaw = expected
        self.assertEqual(kind, actual["kind"])
        for name, target in zip(("x", "y", "z"), (x, y, z)):
            self.assertAlmostEqual(actual[name], target, delta=tolerance)
        self.assertAlmostEqual(actual["yaw"], yaw, delta=yaw_tolerance)

    def test_front_rear_green_panel_and_noisy_depth(self):
        for pose, gate in [
                (camera(), ("red", 1.82, .81, 1.20, math.pi / 6)),
                (camera(), ("blue", 2.55, 1.37, 1.70, -.31)),
                (camera((4.4, 2.65, 1.34), math.pi), ("green", 3.12, 2.55, 1.59, -.51))]:
            with self.subTest(kind=gate[0]):
                bgr, depth, _ = scene(pose, [gate], noise=.009)
                vision = Perception({"confirm_frames": 1})
                gates, _ = vision.update(1., bgr, K, pose, depth)
                self.assertEqual(len(gates), 1)
                self.assertGate(gates[0], gate)

    def test_green_must_have_upper_panel(self):
        pose = camera()
        bgr, depth, _ = scene(pose, [("green", 2., 1., 1.43, .1)], green_panel=False)
        self.assertEqual(Perception({"confirm_frames": 1}).update(1., bgr, K, pose, depth), ([], []))

    def test_multiple_red_through_aperture(self):
        pose = camera()
        expected = [("red", 1.82, 1., 1.43, .09), ("red", 3.62, 1., 1.46, -.25)]
        bgr, depth, _ = scene(pose, expected)
        gates, _ = Perception({"confirm_frames": 1}).update(1., bgr, K, pose, depth)
        self.assertEqual(len(gates), 2)
        for actual, wanted in zip(sorted(gates, key=lambda g: g["x"]), expected):
            self.assertGate(actual, wanted)

    def test_cloud_projection_and_support_rejection(self):
        pose = camera()
        expected = ("green", 2.5, .95, 1.48, .24)
        bgr, depth, rays = scene(pose, [expected])
        xyz = rays[depth > 0][::12] * depth[depth > 0][::12, None] + pose[:3, 3]
        rods = [[2.5, y, h] for h in np.arange(.1, 1.8, .025) for y in (.7, 1.2)]
        cloud = np.vstack((xyz, rods, truss(4.1, 1.75), truss(1.15, 3.15), [np.nan, 0, 0]))
        gates, pillars = Perception({"confirm_frames": 1}).update(1., bgr, K, pose, cloud=cloud)
        self.assertEqual(len(gates), 1)
        self.assertGate(gates[0], expected)
        np.testing.assert_allclose(sorted(pillars), [(1.15, 3.15), (4.1, 1.75)], atol=.02)

    def test_distinct_frames_outlier_memory_and_reset(self):
        vision = Perception({})
        pose = camera()
        gate = ("blue", 2., .95, 1.5, -.21)
        bgr, depth, _ = scene(pose, [gate])
        for time in (10., 10., 10.1):
            self.assertEqual(vision.update(time, bgr, K, pose, depth), ([], []))
        gates, _ = vision.update(10.2, bgr, K, pose, depth)
        self.assertGate(gates[0], gate)
        outlier, wrong_depth, _ = scene(pose, [("blue", 2.24, .95, 1.5, .24)])
        self.assertEqual(vision.update(10.3, outlier, K, pose, wrong_depth)[0], gates)
        blank = np.zeros_like(bgr)
        self.assertEqual(vision.update(22., blank, K, pose)[0], gates)
        self.assertEqual(vision.update(0., blank, K, pose), ([], []))

    def test_monocular_opt_in(self):
        pose = camera()
        expected = ("blue", 2.4, 1.14, 1.5, .30)
        bgr, _, _ = scene(pose, [expected])
        self.assertEqual(Perception({"confirm_frames": 1}).update(1., bgr, K, pose), ([], []))
        config = {"confirm_frames": 1, "allow_monocular": True}
        gates, _ = Perception(config).update(1., bgr, K, pose)
        self.assertEqual(len(gates), 1)
        self.assertGate(gates[0], expected, .06, .10)

    def test_wrong_depth_size(self):
        with self.assertRaises(ValueError):
            Perception({}).update(1., np.zeros((32, 32, 3), np.uint8), K, camera(), np.ones((8, 8)))


if __name__ == "__main__":
    unittest.main()

