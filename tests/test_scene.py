"""Regression test from synthetic RGB-D pixels to mission decisions."""
import math
import unittest

import numpy as np

from race_mission.mission import Mission
from race_mission.perception import Perception
from race_mission.planning import Gate, Transit
from race_mission.scene import Scene
from race_mission.simulation import layout, step


def optical_pose(pose):
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[s, 0., c, x], [-c, 0., s, y], [0., -1., 0., z], [0., 0., 0., 1.]])


class SceneTest(unittest.TestCase):
    def test_front_surface_and_opening(self):
        scene = Scene("A")
        first = layout("A")[0][0]
        angle = first["yaw"]
        pose = (first["x"] - math.cos(angle), first["y"] - math.sin(angle), first["z"], angle)
        image, K, depth = scene.render(0., pose)
        self.assertEqual((480, 640, 3), image.shape)
        self.assertEqual((480, 640), depth.shape)
        self.assertEqual(np.uint8, image.dtype)
        self.assertEqual(np.float32, depth.dtype)
        self.assertTrue(np.isfinite(depth).all())
        self.assertGreater(2*math.atan(320./K[0, 0]), math.pi/2)
        self.assertGreater(2*math.atan(240./K[1, 1]), math.radians(70))
        self.assertAlmostEqual(depth[140, 320], .97, delta=.002)
        self.assertTrue(depth[240, 320] > 1.03 or depth[240, 320] == 0)
        self.assertGreater(int(image[140, 320, 2]), 180)

    def test_closed_loop(self):
        # Geometric fixtures are accessible only to the renderer and test oracle.
        # The mission sees the map inferred from actual pixels and points.
        for name in "ABC":
            with self.subTest(layout=name):
                self.check_course(name, 0)

    def test_seeded_layouts(self):
        for name, seed in zip("ABC", (101, 202, 303)):
            with self.subTest(layout=name, seed=seed):
                self.check_course(name, seed)

    def test_reproducible_course(self):
        for name in "ABC":
            reference = layout(name)
            for seed in range(1, 51):
                gates, pillars = layout(name, seed)
                self.assertEqual((gates, pillars), layout(name, seed))
                self.assertNotEqual(gates, reference[0])
                self.assertNotEqual(pillars, reference[1])
                self.assertCountEqual([g["kind"] for g in gates], ["red"]*3+["blue"]*2+["green"])
                self.assertEqual(len(pillars), 2)
                for g in gates:
                    valid = Gate.observation(g)
                    self.assertLessEqual(abs(valid.yaw), math.pi/6)
                    # A rotated 0.9 m square with 60 mm frame thickness stays inside the field.
                    self.assertLessEqual(.45, valid.y)
                    self.assertLessEqual(valid.y, 4.55)
            self.assertEqual(reference, layout(name))
        for seed in (-1, 2**31, 1.5, True):
            with self.assertRaises(ValueError):
                layout("A", seed)

    def check_course(self, name, seed):
        scene, vision, mission = Scene(name, seed), Perception({}), Mission({})
        pose = (.65, .85, 0., 0.)
        expected, pillars = layout(name, seed)
        dt = .2
        passed, monitor = [], None
        for i in range(601):
            t = i * dt
            bgr, K, depth = scene.render(t, pose)
            gates, detected = vision.update(t, bgr, K, optical_pose(pose), depth, scene.cloud())
            result = mission.tick(t, pose, gates, detected)
            self.assertFalse(result["abort"], result)
            if monitor is not None:
                monitor.update(pose)
                self.assertFalse(monitor.failed, "aircraft clipped actual frame")
            for event in result["events"]:
                if event["event"] == "entry":
                    self.assertIsNone(monitor, "previous gate not fully cleared")
                    index = len(passed)
                    actual = Gate.observation(expected[index]).forward(index // 2)
                    self.assertEqual(event["kind"], actual.kind)
                    self.assertGreater(math.cos(actual.yaw - event["yaw"]), .98)
                    monitor = Transit(actual, mission.body, pose)
                if event["event"] == "pass":
                    passed.append(event["gate"])
            if monitor is not None and monitor.passed:
                monitor = None
            if result["done"]:
                break
            pose = step(pose, result, dt)
        self.assertTrue(result["done"], result)
        self.assertIsNone(monitor)
        self.assertEqual(passed, [1, 2, 3, 4, 5, 6])
        np.testing.assert_allclose(sorted(detected), sorted(pillars), atol=.04)
        np.testing.assert_allclose(pose[:3], [4.35, 4.15, 0.], atol=.06)


if __name__ == "__main__":
    unittest.main()

