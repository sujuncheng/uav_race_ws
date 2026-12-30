"""Race geometry in the southwest-origin field frame, metres and radians."""
import heapq
from dataclasses import dataclass
from math import atan2, cos, dist, hypot, isfinite, pi, sin, sqrt

FRAME_HALF_THICKNESS = 0.03
OPENING_RADIUS = 0.35
FIELD = 5.0
START = (0.65, 0.85)
FINISH = (4.35, 4.15)


def wrap(angle):
    return atan2(sin(angle), cos(angle))


@dataclass(frozen=True)
class Envelope:
    radius: float
    half_height: float
    margin: float

    @property
    def width(self):
        return self.radius + self.margin

    @property
    def height(self):
        return self.half_height + self.margin

    @property
    def half_ring_depth(self):
        # Equal vertical slack to the cover and to the arc at the outer corners.
        return sqrt(OPENING_RADIUS**2 - self.width**2) / 2.0

    def __post_init__(self):
        if not (0 < self.radius < OPENING_RADIUS and self.half_height > 0 and
                self.margin >= 0 and self.width < OPENING_RADIUS and
                self.height < self.half_ring_depth):
            raise ValueError("Aircraft envelope including margin cannot fit the lower semicircle")


@dataclass(frozen=True)
class Gate:
    kind: str
    x: float
    y: float
    z: float
    yaw: float

    @classmethod
    def observation(cls, raw):
        yaw = float(raw["yaw"])
        if not isfinite(yaw):
            raise ValueError("Invalid yaw")
        # Every sensed normal has a pi ambiguity. Resolve it after row assignment.
        yaw = wrap(yaw + (pi if cos(yaw) < 0 else 0))
        x, y, z = (float(raw[k]) for k in ("x", "y", "z"))
        if (raw["kind"] not in ("blue", "red", "green") or
                not (0 < x < FIELD and 0 < y < FIELD and 1.2 <= z <= 1.7) or
                abs(yaw) > pi/6 + 1e-8):
            raise ValueError("Gate outside V9 limits")
        return cls(raw["kind"], x, y, z, yaw)

    def forward(self, lane):
        return Gate(self.kind, self.x, self.y, self.z, wrap(self.yaw + (pi if lane == 1 else 0)))

    def target(self, offset, body):
        z = self.z - (body.half_ring_depth if self.kind == "green" else 0.)
        return (self.x + offset*cos(self.yaw), self.y + offset*sin(self.yaw), z, self.yaw)

    def local(self, p):
        dx, dy = p[0] - self.x, p[1] - self.y
        return (dx*cos(self.yaw) + dy*sin(self.yaw),
                dy*cos(self.yaw) - dx*sin(self.yaw), p[2] - self.z)

    def fits(self, lateral, dz, body):
        # The protected cylinder is bounded by a rectangle in the gate plane.
        u, v = abs(lateral) + body.width, abs(dz) + body.height
        if self.kind == "blue":
            return max(u, v) <= OPENING_RADIUS
        return (hypot(u, v) <= OPENING_RADIUS and
                (self.kind != "green" or dz + body.height <= 0))


def ordered_lanes(gates):
    """Return known pairs in course order. Do not infer an ID from a lone detection."""
    if len(gates) == 6:
        ordered = sorted(gates, key=lambda g: g.y)
        rows = [ordered[i:i+2] for i in range(0, 6, 2)]
    else:
        # The drawing shows three separated horizontal legs. Before the full map
        # is visible, only accept pairs within the same inferred third.
        rows = [[], [], []]
        for g in gates:
            rows[min(2, int(3*g.y / FIELD))].append(g)
    result = []
    for lane, row in enumerate(rows):
        if len(row) != 2 or abs(row[0].x - row[1].x) < 0.1:
            result.append([])
        else:
            result.append([g.forward(lane) for g in sorted(
                row, key=lambda g: g.x, reverse=lane == 1)])
    return result


class Transit:
    """Track a continuous, directed, clear traversal of a frozen gate estimate."""
    def __init__(self, gate, body, entry):
        self.gate, self.body = gate, body
        self.prev = gate.local(entry)
        self.bound = FRAME_HALF_THICKNESS + body.radius
        if self.prev[0] >= -self.bound:
            raise ValueError("Need a full entry-side sample")
        self.entered = False
        self.failed = False
        self.passed = False

    def update(self, pose):
        a = self.prev
        b = self.prev = self.gate.local(pose)
        if self.failed or self.passed:
            return
        if max(a[0], b[0]) < -self.bound:
            return
        self.entered = True
        if b[0] < -self.bound:
            self.failed = True  # reversed out before clearing the exit face
            return
        # Both endpoints of the portion overlapping the thick frame must fit.
        # The inset opening is convex, so the interpolating segment fits too.
        dn = b[0] - a[0]
        lo, hi = 0., 1.
        if abs(dn) > 1e-9:
            t1 = (-self.bound - a[0]) / dn
            t2 = (self.bound - a[0]) / dn
            lo, hi = max(0., min(t1, t2)), min(1., max(t1, t2))
        for t in (lo, hi):
            side, dz = (a[i] + t*(b[i] - a[i]) for i in (1, 2))
            if not self.gate.fits(side, dz, self.body):
                self.failed = True
                return
        self.passed = b[0] > self.bound and dn > 0


class Box:
    """Oriented inflated footprint with a segment/slab intersection test."""
    def __init__(self, x, y, normal, tangent, yaw=0.):
        self.x, self.y, self.ext = x, y, (normal, tangent)
        self.c, self.s = cos(yaw), sin(yaw)

    def local(self, p):
        dx, dy = p[0] - self.x, p[1] - self.y
        return dx*self.c + dy*self.s, dy*self.c - dx*self.s

    def corners(self, pad):
        for i in (-1., 1.):
            for j in (-1., 1.):
                u, v = i*(self.ext[0]+pad), j*(self.ext[1]+pad)
                yield self.x + u*self.c - v*self.s, self.y + u*self.s + v*self.c

    def intersects(self, a, b):
        lo, hi = 0., 1.
        for u, v, extent in zip(self.local(a), self.local(b), self.ext):
            if abs(v-u) < 1e-9:
                if abs(u) > extent:
                    return False
                continue
            t1, t2 = (-extent-u)/(v-u), (extent-u)/(v-u)
            lo, hi = max(lo, min(t1, t2)), min(hi, max(t1, t2))
            if lo > hi:
                return False
        return True


class Airspace:
    """Treat unselected gates as closed, route around them and both trusses."""
    def __init__(self, body, gates, pillars, tracking=0.):
        self.border = r = body.width
        # Enclose each 200 mm square even if it is rotated.
        truss = .1*sqrt(2)+r+tracking
        self.boxes = [Box(x, y, truss, truss) for x, y in pillars]
        self.boxes += [Box(g.x, g.y, FRAME_HALF_THICKNESS+r+tracking, .45+r+tracking, g.yaw)
                       for g in gates]

    def inside(self, p):
        return all(self.border <= q <= FIELD-self.border for q in p[:2])

    def clear(self, a, b):
        return (self.inside(a) and self.inside(b) and
                not any(box.intersects(a, b) for box in self.boxes))

    def route(self, start, goal):
        """Shortest visible polyline around conservative footprints, excluding start."""
        a, b = tuple(start[:2]), tuple(goal[:2])
        if self.clear(a, b):
            return [b]
        if not self.clear(a, a) or not self.clear(b, b):
            return []
        points = [a, b]
        for box in self.boxes:
            for p in box.corners(.08):
                if self.clear(p, p):
                    points.append(p)
        lengths, frontier = {0: 0.}, [(0., 0, [])]
        while frontier:
            cost, i, route = heapq.heappop(frontier)
            if i == 1:
                return route
            if cost > lengths[i]:
                continue
            for j, p in enumerate(points):
                distance = cost + dist(points[i], p)
                if distance < lengths.get(j, float("inf")) and self.clear(points[i], p):
                    lengths[j] = distance
                    heapq.heappush(frontier, (distance, j, route + [p]))
        return []
