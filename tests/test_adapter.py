import math
import json
import unittest
from tempfile import TemporaryDirectory

import numpy as np
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField, Range
import rospy
from race_mission.sensors import height_above_floor

from race_mission.control import Guidance, Journal
from race_mission.sensors import Frames, calibrated, image_array, interpolate, xyz


class AdapterTest(unittest.TestCase):
    def test_pose_cloud_camera_and_velocity_frames(self):
        frames = Frames({"map_start": [2., 1., -.1], "map_yaw": math.pi/2,
                         "camera_xyz": [.08, .1, 0.]})
        q = (0., 0., 0., 1.)
        expected = [.65, .85, 0.]
        ray = [1., 0., 0.]
        np.testing.assert_allclose(frames.field_pose([2., 1., -.1], q), [*expected, math.pi/2], atol=1e-7)
        np.testing.assert_allclose(frames.to_map_velocity(0., 1.), (1., 0.), atol=1e-7)
        optical = frames.camera([2., 1., -.1], q)
        np.testing.assert_allclose(optical[:3, 3], np.array(expected)+[-.1, .08, 0.], atol=1e-7)
        np.testing.assert_allclose(optical[:3, 2], frames.rotation @ ray)
        with self.assertRaises(ValueError):
            Frames(dict(body_from_optical=np.diag([-1, 1, 1])))

    def test_pose_sampling(self):
        samples = [(1., np.zeros(3), [0., 0., 0., 1.]),
                   (1.1, np.ones(3), [0., 0., 1., 0.])]
        p, q = interpolate(samples, 1.05, .10)
        np.testing.assert_allclose(p, [.5, .5, .5])
        self.assertAlmostEqual(abs(q[2]), math.sqrt(.5))
        self.assertIsNone(interpolate(samples, 1.5, .10))

    def test_big_endian_and_padding(self):
        depth = Image(width=2, height=1, encoding="16UC1", step=6, is_bigendian=True,
                      data=bytes.fromhex("03e807d00000"))
        np.testing.assert_allclose(image_array(depth), [[1., 2.]])
        rgb = Image(width=2, height=1, encoding="rgb8", step=8, data=bytes(range(8)))
        self.assertEqual(image_array(rgb)[0, 0].tolist(), [2, 1, 0])
        camera = CameraInfo(width=2, height=1)
        rgb.header.frame_id = camera.header.frame_id = "camera"
        with self.assertRaises(ValueError):
            calibrated(rgb, camera)
        camera.K = [5., 0., 1., 0., 5., .5, 0., 0., 1.]
        depth.header.frame_id = "different_frame"
        with self.assertRaises(ValueError):
            calibrated(rgb, camera, depth)
        depth.header.frame_id = "camera"
        self.assertEqual(calibrated(rgb, camera, depth)[0].shape, (1, 2, 3))
        fields = [PointField(name=k, offset=i*4, datatype=7, count=1) for i, k in enumerate("xyz")]
        data = np.array([[1, 2, 3, 0, 0], [4, np.nan, 5, 0, 0]], dtype=">f4")
        points = PointCloud2(width=1, height=2, fields=fields, is_bigendian=True, point_step=16,
                             row_step=20, data=data.tobytes())
        np.testing.assert_allclose(xyz(points), [[1, 2, 3]])
        points.row_step = 4
        with self.assertRaises(ValueError):
            xyz(points)

    def test_limits_and_shortest_yaw(self):
        g = Guidance({})
        vx, vy, vz, w = g.velocity([.3, .4, 0., 3.1], [4., 4., 1., -3.1])
        self.assertAlmostEqual(math.hypot(vx, vy), .7)
        self.assertAlmostEqual(vz, .38)
        self.assertTrue(0 < w < .2)
        for bad in [(1., 1., math.nan, 0.), (6., 1., 1., 0.)]:
            with self.assertRaises(ValueError):
                g.velocity([0]*4, bad)

    def test_downward_range_and_mount_compensation(self):
        msg = Range(min_range=.002, max_range=6.0, range=.94)
        msg.header.stamp = rospy.Time.from_sec(8.)
        q = [0., 0., 0., 1.]
        self.assertIsNone(height_above_floor(msg, q, .04, 8.2))
        self.assertAlmostEqual(height_above_floor(msg, q, .04, 8.02), .90)
        phi = .26
        q = [0., math.sin(phi/2), 0., math.cos(phi/2)]
        h = height_above_floor(msg, q, .04, 8., [.25, 0., 0.])
        self.assertAlmostEqual(h, .94*math.cos(phi)+.25*math.sin(phi)-.04)
        msg.range = float("inf")
        self.assertIsNone(height_above_floor(msg, q, .04, 8.))

    def test_derivative_brakes_on_a_measured_approach(self):
        guide = Guidance({"horizontal_damping": 1.25})
        guide.observe(1.0, (1., 1., 1., 0.))
        guide.observe(1.2, (1.1, 1., 1., 0.))
        self.assertLess(guide.velocity([1.1, 1., 1., 0.], [1.12, 1., 1., 0.])[0], 0.)

    def test_non_overwriting_log(self):
        with TemporaryDirectory() as root:
            journal = Journal(root)
            journal.finish(success=True)
            self.assertTrue(json.loads((journal.dir/"result.json").read_text())["success"])
            with self.assertRaises(FileExistsError):
                Journal(root)
