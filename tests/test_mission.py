"""Race regression tests. All coordinates are metres in the field frame."""
import math
import unittest

from race_mission.mission import Mission
from race_mission.planning import (Airspace, Envelope, Gate, START, Transit,
                                   ordered_lanes)
from race_mission.scoring import score
from race_mission.simulation import layout, run, step


BODY = Envelope(.13, .065, .025)


class GeometryTests(unittest.TestCase):
    def test_middle_heading_and_full_map(self):
        gates, _ = layout("A")
        for i in (0, 2, 5):
            gates[i]["yaw"] += math.pi
        rows = ordered_lanes([Gate.observation(g) for g in reversed(gates)])
        self.assertEqual([g.x for row in rows for g in row], [g["x"] for g in gates])
        self.assertAlmostEqual(math.degrees(rows[1][0].yaw), -160)
        self.assertLess(rows[1][0].target(.45, BODY)[1], rows[1][0].y)

    def test_apertures_and_protected_envelope(self):
        red = Gate("red", 1., 1., 1.4, 0.)
        blue = Gate("blue", 1., 1., 1.4, 0.)
        green = Gate("green", 1., 1., 1.4, 0.)
        self.assertTrue(blue.fits(.15, .18, BODY))
        self.assertFalse(red.fits(.15, .18, BODY))
        self.assertFalse(green.fits(0., -.05, BODY))
        self.assertFalse(green.fits(.14, -.19, BODY))
        self.assertTrue(green.fits(0., green.target(0, BODY)[2]-green.z, BODY))
        with self.assertRaises(ValueError):
            Envelope(.18, .16, .015)

    def test_exit_face_and_direction(self):
        gate = Gate("red", 1., 1., 1.4, 0.)
        monitor = Transit(gate, BODY, gate.target(-.40, BODY))
        for x in (-.01, 0., .031, .158):
            monitor.update(gate.target(x, BODY))
            self.assertFalse(monitor.passed)
        monitor.update(gate.target(.161, BODY))
        self.assertTrue(monitor.passed)
        with self.assertRaises(ValueError):
            Transit(gate, BODY, gate.target(.4, BODY))
        monitor = Transit(gate, BODY, gate.target(-.4, BODY))
        monitor.update(gate.target(.01, BODY))
        monitor.update(gate.target(-.3, BODY))
        self.assertTrue(monitor.failed)
        self.assertFalse(monitor.passed)

    def test_swept_opening_even_between_samples(self):
        gate = Gate("red", 1., 1., 1.4, 0.)
        mid = Transit(gate, BODY, (.6, 1.0, 1.4))
        mid.update((1.4, 1.5, 1.4))
        self.assertTrue(mid.failed)
        self.assertFalse(mid.passed)

    def test_keep_clear_detour_after_a_small_tracking_error(self):
        gates, pillars = layout("A")
        mission = Mission({})
        mission.events = []
        mission._map(gates, pillars)
        goal = mission.gates[2].forward(1).target(-mission.entry, mission.body)
        mission.pose = (3.25, 1.94, 1.5, 0.)
        waypoint = mission._navigate(goal)["goal"]
        self.assertGreater(waypoint[0], 3.8)
        mission.pose = (3.48, 1.98, 1.5, 0.)
        self.assertFalse(mission.wide.clear(mission.pose, waypoint))
        self.assertTrue(mission.space.clear(mission.pose, waypoint))
        self.assertEqual(mission._navigate(goal)["goal"], waypoint)
        # A newly observed physical obstruction must still change the segment.
        mission._map(gates, [(3.86, 2.16), pillars[1]])
        self.assertFalse(mission.space.clear(mission.pose, waypoint))
        self.assertNotEqual(mission._navigate(goal)["goal"], waypoint)

    def test_detour_and_blocked_destination(self):
        world = Airspace(BODY, [], [(2., 2.)])
        self.assertFalse(world.clear((1., 2.), (3., 2.)))
        pts = world.route((1., 2.), (3., 2.))
        self.assertGreaterEqual(len(pts), 3)
        self.assertEqual(pts[-1], (3., 2.))
        self.assertTrue(all(world.clear(a, b) for a, b in zip([(1., 2.)]+pts, pts)))
        self.assertFalse(world.route((1., 2.), (2., 2.)))
        self.assertFalse(world.route((1., 2.), (5., 2.)))


class MissionTests(unittest.TestCase):
    def test_all_layouts_with_partial_front_view(self):
        for label, half in zip("ABC", (5, 3, 4)):
            with self.subTest(layout=label):
                outcome = run(label)
                self.assertTrue(outcome["result"]["done"], outcome["result"])
                self.assertLess(outcome["elapsed"], 120)
                passes = [e for e in outcome["events"] if e["event"] == "pass"]
                self.assertEqual([e["gate"] for e in passes], list(range(1, 7)))
                self.assertEqual(passes[half-1]["kind"], "green")
                self.assertEqual([e["direction"] for e in outcome["events"] if e["event"] == "turn"],
                                 ["west", "east"])
                self.assertLess(next(n for t, p, s, n, _ in outcome["path"] if s == "CROSS"), 6)
                self.assertTrue(any(m < 2 for *_, m in outcome["path"]))
                gates, pillars = layout(label)
                # Fixture geometry checks are independent of the mission's map.
                for t, p, s, n, m in outcome["path"]:
                    x, y, z, yaw = p
                    self.assertTrue(.13 <= x <= 4.87 and .13 <= y <= 4.87 and 0 <= z <= 3)
                    for px, py in pillars:
                        self.assertGreater(math.hypot(x-px, y-py), .13+math.sqrt(.02))
                    for g in gates:
                        dx, dy = x - g["x"], y - g["y"]
                        c, a = math.cos(g["yaw"]), math.sin(g["yaw"])
                        lateral = abs(dy*c - dx*a)
                        if abs(dx*c + dy*a) <= .16 and lateral <= .58:
                            h = abs(z-g["z"]) + .065
                            if g["kind"] == "blue":
                                self.assertLess(max(h, lateral+.13), .35)
                            else:
                                self.assertLess(math.hypot(h, lateral+.13), .35)
                            if g["kind"] == "green":
                                self.assertLess(z+.065, g["z"])

    def test_repositioned_and_reordered(self):
        gs, ps = layout("A")
        gs[0]["kind"], gs[4]["kind"] = gs[4]["kind"], gs[0]["kind"]
        gs[0].update(x=1.72, y=.88, yaw=-.2, z=1.65)
        gs[3].update(x=1.55, y=2.43, z=1.24)
        out = run("custom", course=(gs[::-1], ps))
        self.assertTrue(out["result"]["done"])
        first = next(event for event in out["events"] if event["event"] == "entry")
        self.assertEqual(first["kind"], "green")
        self.assertEqual(first["center"], [1.72, .88, 1.65])

    def test_far_gate_requires_inward_scan(self):
        gates, pillars = layout("B")
        # At x=4.66 even a perfectly aimed camera cannot reach x=1.32.
        gates[3].update(x=1.32, y=2.72, z=1.63, yaw=-.25)
        gates[2].update(x=3.64, y=2.38, yaw=.16)
        outcome = run("far_gate", course=(gates, pillars))
        self.assertTrue(outcome["result"]["done"], outcome["events"])
        self.assertEqual(outcome["score"]["passed"], 6)

    def test_scan_without_guessing(self):
        m = Mission({})
        gates, pillars = layout("A")
        for t in range(10):
            r = m.tick(t, (*START, 1.42, 0.), gates[1:2], pillars)
            self.assertEqual(r["state"], "SCAN")
        m = Mission({})
        r = m.tick(0., (*START, 1.42, 0.), gates, [])
        self.assertEqual(r["state"], "SCAN")
        self.assertEqual(r["goal"][:2], list(START))

    def test_reverse_exit_and_retry(self):
        for position in (-.36, -.17, .36):
            with self.subTest(position=position):
                self.check_retry(position)

    def check_retry(self, position):
        m = Mission({})
        gates, pillars = layout("A")
        pose = (*START, 0., 0.)
        missed = False
        events = []
        for i in range(1000):
            r = m.tick(i*.05, pose, gates, pillars)
            events += r["events"]
            if not missed and m.transit and m.transit.entered:
                gate = m.transit.gate
                pose = gate.target(position, BODY)
                if position > 0:  # Miss the opening, finish beyond the outlet.
                    pose = (pose[0], pose[1], pose[2]+.55, pose[3])
                missed = True
            else:
                pose = step(pose, r, .05)
            if r["abort"] or r["done"]:
                break
        self.assertTrue(r["done"])
        self.assertEqual([e["gate"] for e in events if e["event"] == "miss"], [1])
        self.assertEqual([e["gate"] for e in events if e["event"] == "pass"], list(range(1, 7)))

    def test_lost_static_map_and_unexpected_touchdown(self):
        gates, pillars = layout("A")
        m = Mission({})
        m.tick(1., (*START, 1.42, 0.), gates, pillars)
        self.assertEqual(m.tick(2., (*START, 1.42, 0.), gates, [])["abort"], "lost_pillar_map")
        m = Mission({})
        m.tick(1., (*START, 1.42, 0.), gates, pillars)
        self.assertEqual(m.tick(2., (*START, .02, 0.), gates, pillars)["abort"], "unexpected_touchdown")

    def test_clock_and_fence(self):
        m = Mission({})
        self.assertFalse(m.tick(30., (*START, .08, 0.), [], [])["abort"])
        self.assertFalse(m.tick(120., (*START, 1.42, 0.), [], [])["abort"])
        self.assertEqual(m.tick(120.001, (*START, 1.42, 0.), [], [])["abort"], "race_timeout")
        m = Mission({})
        self.assertEqual(m.tick(30.001, (*START, .08, 0.), [], [])["abort"], "takeoff_timeout")
        self.assertIsNone(m.tick(31., (*START, .08, 0.), [], [])["goal"])
        for pose in ((-.01, 2, 1, 0), (*START, 3.001, 0), (*START, float("nan"), 0)):
            self.assertTrue(Mission({}).tick(0., pose, [], [])["abort"])
        m = Mission({})
        m.tick(1., (*START, 0., 0.), [], [])
        self.assertEqual(m.tick(.99, (*START, 0., 0.), [], [])["abort"], "invalid_clock")


class ScoreTests(unittest.TestCase):
    def test_official_examples_and_time_limit(self):
        p = [(i+1, g["kind"], i+2) for i, g in enumerate(layout("B")[0])]
        self.assertEqual(score(p, 60, True, ["G2", "G2", "T1"])["total"], 88)
        self.assertEqual(score(p, 120, True)["total"], 70)
        self.assertEqual(score(p, 120.001, True)["total"], 60)
        self.assertEqual(score(p, 30.05, True)["speed"], 29.97)
        self.assertEqual(score(p, 29., True)["total"], 100)
        self.assertEqual(score(p, 60, True, valid=False)["total"], 0)

    def test_skipped_gate_and_early_landing(self):
        sequence = [(1, "red", 1.), (3, "green", 2.), (2, "red", 3.)]
        self.assertEqual(score(sequence, 60, True)["total"], 30)
        sequence += [(3, "green", 4.), (4, "blue", 120.01)]
        self.assertEqual(score(sequence)["total"], 34)
        self.assertEqual(score([], 10, True)["total"], 0)


if __name__ == "__main__":
    unittest.main()
