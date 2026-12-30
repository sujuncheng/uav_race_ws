"""Offline flight configuration and control-authority tests. No ROS Master."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch
import yaml

from race_mission.configuration import Settings
from race_mission.runner import Round


class ConfigurationTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1]/"src/race_mission/config/vehicle.example.yaml"
        self.cfg = yaml.safe_load(path.read_text(encoding="utf-8"))

    def test_simulated_height_sensors_are_added_to_a_copy(self):
        import subprocess
        import sys
        import xml.etree.ElementTree as ET
        root = Path(__file__).resolve().parents[1]
        with TemporaryDirectory() as tmp:
            src, out = Path(tmp)/"iris/iris.sdf", Path(tmp)/"sim.sdf"
            src.parent.mkdir()
            lidar = Path(tmp)/"lidar/model.sdf"
            lidar.parent.mkdir()
            sensor = ('<sdf><model name="lidar"><link name="link"><visual/>'
                      '<sensor type="ray"><pose>0 0 0 0 1.57 0</pose></sensor></link></model></sdf>')
            lidar.write_text(sensor)
            iris = """<sdf><model name="iris"><link name="base_link">
                      <collision><geometry><box><size>.47 .47 .11</size></box></geometry></collision>
                      <visual><geometry><mesh><scale>1 1 1</scale></mesh></geometry></visual>
                      </link></model></sdf>"""
            src.write_text(iris)
            subprocess.run([sys.executable, str(root/"scripts/add_range.py"), str(src), str(out)],
                           check=True)
            self.assertEqual(src.read_text(), iris)
            model = ET.parse(out).find("model")
            self.assertEqual(model.findtext("link/sensor/plugin/topicName"), "/v9/floor_scan")
            self.assertEqual(model.findtext("link/sensor/ray/scan/horizontal/samples"), "15")
            proxy = model.find("link/collision[@name='guard']")
            self.assertAlmostEqual(float(proxy.findtext("geometry/cylinder/radius")),
                                   self.cfg["mission"]["radius"])
            launch = ET.parse(root/"src/race_mission/launch/sim.launch")
            params = {v.get("name"): v.get("value") for v in launch.findall("node/param")}
            self.assertEqual(params["sensors/range_topic"], "/floor_range")
            self.assertAlmostEqual(float(params["sensors/ground_range"]),
                                   .055+float(model.findtext("link/sensor/pose").split()[2]))
            mount = launch.find("node/rosparam[@param='sensors/range_xyz']")
            self.assertEqual(list(map(float, model.findtext("link/sensor/pose").split()[:3])),
                             yaml.safe_load(mount.text))
            self.assertEqual(lidar.read_text(), sensor)
            nested = model.find("model[@name='lidar0']")
            self.assertIsNone(nested.find("pose"))  # no added lever on model inertia
            self.assertEqual(nested.findtext("link/sensor/pose").split()[:3], ["0.28", "0", "0.22"])
            self.assertEqual(model.findtext("joint/child"), "lidar0::link")
            self.assertEqual(model.findtext("joint/parent"), "base_link")

    def test_example_cannot_fly(self):
        with self.assertRaisesRegex(ValueError, "calibrated"):
            Settings(self.cfg)
        with patch("rospy.get_param", return_value=False), patch("rospy.Publisher") as publisher:
            with self.assertRaisesRegex(ValueError, "calibrated"):
                Round(self.cfg, Mock())
            publisher.assert_not_called()

    def test_valid_local_configuration(self):
        self.cfg["calibrated"] = True
        self.cfg["start_channel"] = 7
        self.assertEqual(Settings(self.cfg).channel, 7)
        with patch("rospy.get_param", return_value=False), patch("rospy.Publisher") as publisher:
            with self.assertRaisesRegex(ValueError, "physical uav_ctrl"):
                Round(self.cfg, Mock())
            publisher.assert_not_called()

    def test_reports_conflicting_configuration(self):
        self.cfg.update(calibrated=True, start_channel=True, sitl=True)
        self.cfg["sensors"]["range_xyz"] = [0, 0, float("nan")]
        self.cfg["guidance"]["horizontal_limit"] = -1
        self.cfg["mission"]["radius"] = 2
        with self.assertRaises(ValueError) as exc:
            Settings(self.cfg)
        for label in ("sitl", "start_channel", "sensors", "guidance", "mission"):
            self.assertIn(label, str(exc.exception))

    def test_distance_sources(self):
        self.cfg["sensors"]["cloud_topic"] = ""
        self.cfg["sensors"]["depth_topic"] = ""
        with self.assertRaisesRegex(ValueError, "sensors"):
            Settings(self.cfg, simulation=True)

    def test_simulation_requires_isolation(self):
        with patch("rospy.get_param", return_value=True), patch.dict("os.environ", V9_ISOLATED=""):
            with self.assertRaisesRegex(ValueError, "isolated network"):
                Round(self.cfg, Mock())

    def test_start_switch_edge(self):
        from mavros_msgs.msg import RCIn
        import rospy
        control = Mock(start=None, signal_channel=3, last_rc=0., low=False)
        msg = RCIn(channels=[1000, 1000, 1900])

        def send(t, pwm):
            msg.channels[2] = pwm
            msg.header.stamp = rospy.Time.from_sec(t)
            with patch("race_mission.runner.stamp", return_value=t):
                Round._rc(control, msg)

        send(2., 1900)   # high at boot
        send(2.1, 1000)
        send(2.8, 1900)  # gap ended the old edge
        send(2.9, 1000)
        send(2.9, 1900)  # duplicate timestamp
        control.begin.assert_not_called()
        send(3., 1900)
        control.begin.assert_called_once_with(None)
