"""Closed-loop kinematic tests. This file is never imported by the flight node."""
import math
import random

from .arena import load, jitter as _jitter

_LAYOUTS = ("A", "B", "C")


def layout(name, seed=0):
    """Fresh test fixtures. Never pass the resolved layout to a flight node."""
    plan, _ = load(layout=name, seed=seed)
    return plan["gates"], [tuple(xy) for xy in plan["pillars"]]


def in_view(pose, point):
    """Rectified camera, 90 x 70 degrees, optical axis along aircraft heading."""
    x, y, z, yaw = pose
    dx, dy = point[0]-x, point[1]-y
    depth = dx*math.cos(yaw) + dy*math.sin(yaw)
    side = dy*math.cos(yaw) - dx*math.sin(yaw)
    return (.15 < depth < 6 and abs(side) < depth and
            abs(point[2]-z) < depth*math.tan(math.radians(35)))


def visible(pose, gate):
    # Avoid credit for grazing or distant views. Use a limited detection range
    # even when many frames happen to fall inside the camera frustum.
    dx, dy = gate["x"]-pose[0], gate["y"]-pose[1]
    distance = math.hypot(dx, dy)
    face = abs(dx*math.cos(gate["yaw"]) + dy*math.sin(gate["yaw"]))
    if distance > 3.3 or face < .5*distance:
        return False
    return all(in_view(pose, (gate["x"] - i*math.sin(gate["yaw"]),
                              gate["y"] + i*math.cos(gate["yaw"]), gate["z"] + j))
               for i in (-.45, .45) for j in (-.45, .45))


def step(pose, result, dt):
    from .planning import wrap
    if result["land"]:
        return (*pose[:2], max(0., pose[2] - .42*dt), pose[3])
    if not result["goal"]:
        return pose
    target = result["goal"]
    delta = [b-a for a, b in zip(pose, target)]
    duration = max(dt, math.hypot(*delta[:2])/.75, abs(delta[2])/.42)
    turn = math.radians(60)*dt
    yaw = wrap(pose[3] + min(turn, max(-turn, wrap(delta[3]))))
    return (*(p + d*dt/duration for p, d in zip(pose[:3], delta)), yaw)


def run(name, dt=.05, config=None, course=None):
    """Feed only accumulated forward observations into a feedback simulation."""
    from .mission import Mission
    from .scoring import score
    params = dict(config or {})
    if course is None:
        plan, _ = load(layout=name, seed=0)
        params.setdefault("field", plan["public"])
        gates, pillars = plan["gates"], plan["pillars"]
    else:
        gates, pillars = course
    seen, columns, hits = {}, {}, {}
    mission = Mission(params)
    pose = (*mission.start, 0., 0.)
    events, path = [], []
    for i in range(int(122 / dt)):
        now = round(i*dt, 8)
        for j, g in enumerate(gates):
            if visible(pose, g):
                hits[j] = hits.get(j, 0) + 1
                if hits[j] >= 3:
                    seen[j] = g
        for j, pillar in enumerate(pillars):
            if all(in_view(pose, (*pillar, z)) for z in (.55, 1.3)):
                columns[j] = pillar
        result = mission.tick(now, pose, list(seen.values())[::-1], list(columns.values()))
        path.append((now, pose, result["state"], len(seen), len(columns)))
        events.extend(result["events"])
        if result["abort"] or result["done"]:
            break
        pose = step(pose, result, dt)
    passes = [(event["gate"], event["kind"], event["time"])
              for event in events if event["event"] == "pass"]
    # In this idealized model the propellers stop at touchdown.
    points = score(passes, now, result["done"], valid=mission.liftoff is not None)
    return dict(layout=name, elapsed=now, result=result, score=points, events=events, path=path)


def perturbations(count, seed):
    """Repeatable geometric variations around the diagrams, for local testing."""
    rng = random.Random(seed)
    for i in range(count):
        plan, _ = load(layout=rng.choice("ABC"), seed=0)
        _jitter(plan["gates"], rng)
        yield run(str(i), config={"field": plan["public"]},
                  course=(plan["gates"], plan["pillars"]))


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", choices=list(_LAYOUTS))
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--stress", type=int, default=0, help="extra randomized courses")
    parser.add_argument("--seed", type=int, default=100)
    args = parser.parse_args()
    success = True
    for name in ([args.layout] if args.layout else _LAYOUTS):
        output = run(name)
        if args.trace:
            for event in output["events"]:
                print(event)
        result = output["result"]
        success &= result["done"] and output["score"]["passed"] == 6
        print("layout", name, result["abort"] or result["state"],
              "elapsed", output["elapsed"], "kinematic estimate", output["score"])
    if args.stress:
        failed = [(o["layout"], o["result"]["abort"]) for o in perturbations(args.stress, args.seed)
                  if not o["result"]["done"] or o["score"]["passed"] != 6]
        print("seed", args.seed, "completed", args.stress-len(failed), "/", args.stress,
              "failures", failed)
        success &= not failed
    if not success:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
