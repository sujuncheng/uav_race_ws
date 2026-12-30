"""World generation and fixture integration, no ROS master or hardware."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from xml.etree import ElementTree as ET

import numpy as np
import yaml

from race_mission import arena
from race_mission.scene import Scene
from race_mission.mission import Mission
from race_mission.sensors import Frames

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / "src/race_mission/config"


def pose(node):
    return np.fromstring(node.findtext("pose"), sep=" ")


def size(node):
    return np.fromstring(node.findtext("geometry/box/size"), sep=" ")


class WorldTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="v9 world ")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.cfg = yaml.safe_load((CFG/"simulation.yaml").read_text())
        self.cfg["base_world"] = str(CFG/self.cfg["base_world"])
        self.objects = yaml.safe_load((CFG/"layouts/A.yaml").read_text())

    def generate(self, *args):
        public = self.root/"config.yaml"
        field = self.root/"field.yaml"
        public.write_text(yaml.safe_dump(self.cfg))
        field.write_text(yaml.safe_dump(self.objects))
        subprocess.run([sys.executable, str(ROOT/"scripts/scene.py"), str(self.root),
                        "--config", str(public), "--objects", str(field), *args],
                       check=True, stdout=subprocess.PIPE)
        self.plan = json.loads((self.root/"scene.json").read_text())
        self.params = yaml.safe_load((self.root/"public.yaml").read_text())
        self.world = ET.parse(self.root/"race.world").find("world")
        self.scene = Scene(plan=self.plan)
        self.mission = Mission(self.params["mission"])
        self.assertEqual(self.mission.start, tuple(self.plan["public"]["start"]))
        np.testing.assert_allclose(Frames(self.params["sensors"]).origin, [*self.mission.start, 0])
        self.assertEqual([float(s) for s in (self.root/"spawn.txt").read_text().split()],
                         list(self.mission.start))
        for key in ("gates", "targets", "motion", "markers", "pillars", "task", "layout", "seed"):
            self.assertNotIn(key+":", (self.root/"public.yaml").read_text())
        for i, xy in enumerate(self.plan["pillars"], 1):
            model = self.model(f"T{i}")
            np.testing.assert_allclose(pose(model)[:2], xy)
            self.assertEqual(len(model.findall("link/collision")), 1)
            for el in ("collision", "visual"):
                shape = model.find("link/"+el)
                np.testing.assert_allclose(size(shape), [.2, .2, 1.8])
                self.assertAlmostEqual(pose(shape)[2], .9)
        self.assertTrue((self.root/"assets/textures/carpet.png").is_file())
        self.assertEqual(self.world.findtext("physics/max_step_size"), "0.004")
        self.assertFalse(self.world.findall(".//plugin"))
        for name in ("T1", "T2"):
            px, py = self.objects["pillars"][name]
            pts = self.scene.cloud()
            self.assertTrue(np.any((np.abs(pts[:, 0]-px) < .101) &
                                   (np.abs(pts[:, 1]-py) < .101) & (pts[:, 2] > 1.78)))

    def model(self, name):
        obj = self.world.find("model[@name='%s']" % name)
        self.assertIsNotNone(obj, name)
        return obj

    def invalid(self):
        path = self.root/"broken.yaml"
        path.write_text(yaml.safe_dump(self.objects))
        with self.assertRaises(ValueError):
            arena.load(objects=path)

    def test_invalid_columns(self):
        self.objects["pillars"]["T1"] = self.objects["pillars"]["T2"]
        self.invalid()
        self.objects["pillars"]["T1"] = [float("nan"), 2]
        self.invalid()
        path = self.root/"duplicate.yaml"
        path.write_text("T1: 1\nT1: 2\n")
        with self.assertRaises(ValueError):
            arena.read(path)

    def test_custom_course_and_direction(self):
        self.cfg.update(start=[.62, .74], finish=[4.41, 4.31])
        self.objects["pillars"]["T2"] = [1.07, 3.42]
        self.objects["gates"]["G3"].update(center=[3.25, 2.62, 1.62], yaw_deg=-19.)
        self.generate()
        self.assertEqual(self.mission.finish, (4.41, 4.31))
        for i, (name, item) in enumerate(self.objects["gates"].items()):
            model = self.model(name)
            obs = self.scene._gates[i]
            np.testing.assert_allclose(pose(model)[:3], item["center"])
            np.testing.assert_allclose([obs["x"], obs["y"], obs["z"]], item["center"])
            self.assertAlmostEqual(pose(model)[5], obs["yaw"]+(np.pi if i in (2, 3) else 0.))
            self.assertAlmostEqual(obs["yaw"], np.deg2rad(item["yaw_deg"]))
            self.assertEqual(obs["kind"], item["kind"])
            pieces = model.findall("link/collision")
            self.assertEqual(len(pieces), 8 if item["kind"] == "blue" else 5)
            if item["kind"] == "blue":
                for box in pieces[:4]:
                    _, y, z = pose(box)[:3]
                    a, b, c = size(box)
                    self.assertAlmostEqual(a, .06)
                    self.assertAlmostEqual(max(abs(y)-b/2, abs(z)-c/2), .35)
            else:
                self.assertEqual(model.findtext("link/collision/geometry/mesh/uri"),
                                 model.findtext("link/visual/geometry/mesh/uri"))

    def test_openings(self):
        self.generate()
        from struct import unpack_from
        for kind in ("red", "green"):
            stl = (self.root/"assets"/(kind+".stl")).read_bytes()
            count, = unpack_from("<I", stl, 80)
            points = np.array([unpack_from("<9f", stl, 96+i*50) for i in range(count)])
            points = points.reshape(-1, 3, 3)
            np.testing.assert_allclose(np.ptp(points.reshape(-1, 3), axis=0), [.06, .9, .9], atol=1e-6)
            # Intersect rays along X through the actual triangle faces.
            faces = points[np.all(points[:, :, 0] > 0, axis=1), :, 1:]
            def blocked(y, z):
                v = faces-[y, z]
                cross = np.cross(v, np.roll(v, -1, axis=1))
                return np.any(np.all(cross >= -1e-9, axis=1))
            self.assertFalse(blocked(0, -.349))
            self.assertFalse(blocked(.27, -.12))
            self.assertTrue(blocked(.351, 0.))
            self.assertTrue(blocked(.01, -.38))
            self.assertEqual(blocked(.04, .1), kind == "green")

    def test_invalid_gates(self):
        g = self.objects["gates"]["G2"]
        g["yaw_deg"] = 31
        self.invalid()
        g["yaw_deg"] = -30
        g["center"][2] = 1.71
        self.invalid()
        g["center"][2] = 1.60
        g["kind"] = "red"
        self.invalid()
