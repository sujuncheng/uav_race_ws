"""Event-driven V9 rescue race. Inputs use the field frame and elapsed ROS time."""
from collections import Counter
from math import dist, isfinite, pi, radians

from .planning import (Airspace, Envelope, FIELD, FINISH, Gate, START,
                       Transit, ordered_lanes, wrap)


class Mission:
    def __init__(self, config):
        field = config.get("field", {})
        self.start = tuple(field.get("start", START))
        self.finish = tuple(field.get("finish", FINISH))
        self.liftoff_z = float(config.get("liftoff_z", .08))
        if not .01 <= self.liftoff_z <= .15:
            raise ValueError("Invalid liftoff threshold")
        self.body = Envelope(float(config.get("radius", .13)),
                             float(config.get("half_height", .065)),
                             float(config.get("margin", .025)))
        self.tracking = float(config.get("tracking_reserve", .06))
        if not 0 <= self.tracking <= .15:
            raise ValueError("Invalid additional tracking reserve")
        self.gear = float(config.get("gear_radius", .10))
        self.survey_z = float(config.get("survey_z", 1.42))
        self.entry = float(config.get("entry_distance", .43))
        self.max_retries = int(config.get("max_retries", 3))
        self.require_pillars = config.get("require_pillars", True)
        if not (0 < self.gear <= self.body.radius and 1 <= self.survey_z <= 1.8 and
                self.body.width + .12 < self.entry <= 1 and self.max_retries >= 0 and
                isinstance(self.require_pillars, bool)):
            raise ValueError("Invalid race geometry or retry settings")
        self.state = "TAKEOFF"
        self.failure = ""
        self.last = None
        self.liftoff = None
        self.passed = []
        self.transit = None
        self.retry = 0
        self.route = []
        self.scan = 0
        self.settled = None
        self.exit = None
        self.columns_observed = False

    def _event(self, event, **data):
        self.events.append(dict(event=event, time=self.last, **data))

    def _result(self, goal=None):
        return dict(state=self.state, goal=list(goal) if goal is not None else None,
                    land=self.state == "LAND", done=self.state == "DONE",
                    abort=self.failure, events=self.events)

    def _abort(self, reason):
        self.failure = reason
        self.state = "ABORT"
        self._event("abort", reason=reason)
        return self._result()

    def _near(self, goal, tolerance=.04):
        return (dist(self.pose[:3], goal[:3]) <= tolerance and
                abs(wrap(self.pose[3] - goal[3])) <= radians(7))

    def _stable(self, goal, duration):
        if not self._near(goal):
            self.settled = None
        elif self.settled is None:
            self.settled = self.last
        else:
            return self.last - self.settled >= duration
        return False

    def _navigate(self, goal):
        # A new obstacle invalidates the current segment immediately. Recheck the
        # next segment from the real pose before cutting any waypoint corner.
        # Prefer a corridor wider than the safety envelope to absorb tracking
        # lag. Keep the non-negotiable envelope when leaving a tight exit.
        space = self.wide if (self.wide.clear(self.pose, self.pose) and
                              self.wide.clear(goal, goal)) else self.space
        if space.clear(self.pose, goal):
            self.route = []
            return self._result(goal)
        # The extra tracking reserve is for planning. Small deviations into
        # that band must not keep sending us back to a corner already cleared.
        if (not self.route or dist(self.route[-1], goal[:2]) > .025 or
                not self.space.clear(self.pose, self.route[0]) or
                dist(self.pose[:2], self.route[0]) < .045):
            self.route = space.route(self.pose, goal)
            if not self.route and space is not self.space:
                self.route = self.space.route(self.pose, goal)
        if not self.route:
            return self._abort("no_clear_path")
        return self._result((*self.route[0], goal[2], goal[3]))

    def _survey(self, lane):
        self.state = "SCAN"
        left = lane != 1
        heading = 0. if left else pi
        # Cover the whole horizon at S if both columns are not yet mapped.
        if self.require_pillars and len(self.pillars) < 2:
            yaw = wrap(radians((self.scan % 8)*45))
            goal = (*self.start, self.survey_z, yaw)
            if self._stable(goal, .38):
                self.scan += 1
                self.settled = None
            return self._result(goal)
        # Change the viewpoint along the open turning corridor. This separates
        # co-linear frames in the image and gives a full view of the near ring.
        x = .34 if left else FIELD - .34
        center = (.85, 2.50, 4.15)[lane]
        views = [(x, center, 0), (x, center+.52, -24), (x, center-.52, 24),
                 (x, center-.52, 0), (x, center+.52, 0), (x, center, 25),
                 (x, center, -25), (x, center+.85, -19), (x, center-.85, 19),
                 (x, center+1.0, -34), (x, center-1.0, 34)]
        # Lateral motion alone cannot bring a distant second gate into range.
        # Repeat the survey one step inward after an unsuccessful sweep.
        shift = .35 if left else -.35
        views += [(a+shift, b, angle) for a, b, angle in views]
        for _ in views:
            px, py, angle = views[self.scan % len(views)]
            goal = (px, py, self.survey_z, wrap(heading + radians(angle if left else -angle)))
            if self.space.clear(goal, goal):
                if self._stable(goal, .38):
                    self.scan += 1
                    self.settled = None
                return self._navigate(goal)
            self.scan += 1
        return self._abort("no_clear_survey_view")

    def _free_corridor(self, gate):
        others = [g for g in self.gates if g.kind != gate.kind or
                  dist((g.x, g.y), (gate.x, gate.y)) > .20]
        return Airspace(self.body, others, self.pillars)

    def _approach(self, gate):
        self.state = "RECOVER" if self.retry else "APPROACH"
        corridor = self._free_corridor(gate)
        # Keep room for the aircraft to clear the back face even on a short run.
        for offset in (self.entry, self.body.width + .145):
            entry, exit_goal = (gate.target(d, self.body) for d in (-offset, offset))
            if corridor.clear(entry, exit_goal):
                break
        else:
            return self._abort("gate_corridor_blocked")
        if not self._stable(entry, .15):
            return self._navigate(entry)
        self.settled = None
        self.transit = Transit(gate, self.body, self.pose)
        self.exit = exit_goal
        self.state = "CROSS"
        self._event("entry", gate=len(self.passed)+1, kind=gate.kind,
                    yaw=gate.yaw, center=[gate.x, gate.y, gate.z], height=self.exit[2])
        return self._result(self.exit)

    def _cross(self):
        monitor = self.transit
        monitor.update(self.pose)
        if monitor.failed:
            self.retry += 1
            self._event("miss", gate=len(self.passed)+1, retry=self.retry)
            self.transit = None
            self.settled = None
            if self.retry > self.max_retries:
                return self._abort("retry_limit")
            if not self.space.clear(self.pose, self.pose):
                # A reversal can leave the body just outside the physical face
                # but inside the route planner's extra margin. Back straight out.
                n, u, v = monitor.gate.local(self.pose)
                if n < -monitor.bound and monitor.gate.fits(u, v, self.body):
                    self.state = "BACK_OUT"
                    self.backout_gate = monitor.gate
                    self.backout = monitor.gate.target(-self.entry, self.body)
                    return self._back_out()
                return self._abort("insufficient_frame_clearance")
            # Route around the closed footprint before re-entering. No reverse
            # crossing is credited, and the next ID remains unchanged.
            return self._approach(monitor.gate)
        if not self._free_corridor(monitor.gate).clear(self.pose, self.exit):
            return self._abort("obstacle_on_exit")
        if monitor.passed:
            self.passed.append(monitor.gate)
            self._event("pass", gate=len(self.passed), kind=monitor.gate.kind)
            self.state = "EXIT"
            self.transit = None
            self.retry = self.scan = 0
            if len(self.passed) in (2, 4):
                self._event("turn", direction="west" if len(self.passed) == 2 else "east")
        return self._result(self.exit)

    def _back_out(self):
        if not self._free_corridor(self.backout_gate).clear(self.pose, self.backout):
            return self._abort("blocked_recovery")
        if self.space.clear(self.pose, self.pose):
            return self._approach(self.backout_gate)
        return self._result(self.backout)

    def _map(self, gates, pillars):
        self.gates = [Gate.observation(g) for g in gates]
        self.pillars = [(float(x), float(y)) for x, y in pillars]
        counts = Counter(g.kind for g in self.gates)
        if (counts["green"] > 1 or counts["red"] > 3 or counts["blue"] > 2 or
                len(self.pillars) > 2 or
                any(not (0 <= x <= FIELD and 0 <= y <= FIELD) for x, y in self.pillars)):
            raise ValueError("Invalid observations")
        self.space = Airspace(self.body, self.gates, self.pillars)
        self.wide = Airspace(self.body, self.gates, self.pillars, self.tracking)

    def tick(self, now, pose, gates, pillars):
        """Time zero is the referee signal. Pass the accumulated onboard map."""
        self.events = []
        if self.state in ("ABORT", "DONE"):
            return self._result()
        if not isfinite(now) or now < 0 or (self.last is not None and now < self.last):
            return self._abort("invalid_clock")
        self.last = now
        self.pose = tuple(pose)
        if len(self.pose) != 4 or not all(isfinite(v) for v in self.pose):
            return self._abort("invalid_pose")
        x, y, z, _ = self.pose
        if not (0 <= x <= FIELD and 0 <= y <= FIELD and -.10 <= z <= 3):
            return self._abort("geofence")
        if self.liftoff is None:
            if now > 30:
                return self._abort("takeoff_timeout")
            if dist((x, y), self.start) + self.gear > .4:
                return self._abort("outside_start")
            if z >= self.liftoff_z:
                self.liftoff = now
                self._event("takeoff")
        if now > 120:
            return self._abort("race_timeout")
        if self.state == "LAND":
            if dist((x, y), self.finish) + self.gear > .4:
                return self._abort("landing_outside_pad")
            if z <= .05:
                self.state = "DONE"
                self._event("touchdown")
            return self._result()
        if self.state != "TAKEOFF" and z <= .05:
            return self._abort("unexpected_touchdown")
        if self.state == "TAKEOFF":
            if z < self.survey_z - .05:
                return self._result((*self.start, self.survey_z, 0.))
            self.state = "SCAN"
        try:
            self._map(gates, pillars)
        except (KeyError, ValueError, TypeError):
            return self._abort("invalid_observations")
        if self.require_pillars and self.columns_observed and len(self.pillars) < 2:
            return self._abort("lost_pillar_map")
        self.columns_observed |= len(self.pillars) == 2
        if self.state == "BACK_OUT":
            return self._back_out()
        if self.state == "CROSS":
            return self._cross()
        if self.state == "EXIT":
            if not self._near(self.exit, .065):
                if not self._free_corridor(self.passed[-1]).clear(self.pose, self.exit):
                    return self._abort("exit_blocked")
                return self._result(self.exit)
            self.settled = None
        index = len(self.passed)
        if index == 6:
            self.state = "FINISH"
            goal = (*self.finish, .65, 0.)
            if self._stable(goal, .35):
                self.state = "LAND"
                self._event("request_land")
                return self._result()
            return self._navigate(goal)
        rows = ordered_lanes(self.gates)
        lane = index // 2
        for i, past in enumerate(self.passed):
            if not rows[i//2]:
                return self._abort("lost_static_map")
            measured = rows[i//2][i % 2]
            if measured.kind != past.kind or dist((past.x, past.y), (measured.x, measured.y)) > .20:
                return self._abort("inconsistent_gate_order")
        if (self.require_pillars and len(self.pillars) < 2) or not rows[lane]:
            return self._survey(lane)
        return self._approach(rows[lane][index % 2])
