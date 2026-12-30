#!/usr/bin/env python3
"""Review the isolated fixture only, after ROS nodes and controller have exited."""
import argparse
import json
from math import cos, sin, hypot, sqrt, dist, pi
from pathlib import Path
from race_mission import arena
from race_mission.scoring import score


def load(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def check(ok, description):
    if not ok:
        raise ValueError(description)


def transit(track, local, bound, fits):
    """Find a complete forward crossing using the simulated FCU's 40 Hz samples."""
    entered = False
    previous = None
    for t, pose in track:
        d, u, h = local(pose)
        if d < -bound:
            entered = True
        elif entered and d <= bound:
            entered = fits(u, h)
        elif entered and d > bound:
            if previous is not None and -bound <= previous <= bound:
                return t
            entered = False
        previous = d
    return None


def verify(directory, fault="none"):
    result = json.loads((directory/"result.json").read_text())
    raw = load(directory/"fixture.jsonl")
    setup = raw[0]["scene"]
    snapshot = directory/"scene.json"
    plan = None
    if snapshot.is_file() or raw[0].get("snapshot"):
        plan = json.loads(snapshot.read_text())
        check(all(plan[k] == v for k, v in setup.items()), "Scene snapshot mismatch")
    check(result["simulation"] is True and fault == raw[0]["fault"], "Not a matching test run")
    events = load(directory/"events.jsonl")
    trace = load(directory/"flight.jsonl")
    ctrl = [row for row in raw if "pose" in row]
    get = lambda key: [r for r in events if r["event"] == key]
    if fault != "none":
        expected = {"camera": "stale_vision_or_cloud", "takeover": "authority_lost",
                    "abort": "interrupted"}
        check(not result["success"] and result["reason"] == expected[fault], result)
        check(not get("request_land"), "Land requested after fault")
        return dict(fault=fault, stopped=result["reason"], simulation=True)
    check(result["success"] and result["state"] == "LANDED", result)
    # PX4 can restore the previous mode in the very same message as disarm.
    # Check the last armed phase and the subsequent latch, matching uav_ctrl.
    cut = next((i for i, row in enumerate(ctrl) if not row["armed"]), None)
    check(cut and ctrl[cut-1]["mode"] == "AUTO.LAND" and
          not any(row["armed"] for row in ctrl[cut:]), "No automatic disarm after AUTO.LAND")
    ctrl = ctrl[:cut+1]
    cfg = json.loads((directory/"config.json").read_text())["mission"]
    track = [(e["elapsed"], e["pose"]) for e in ctrl]
    liftoff = next(t for t, p in track if p[2] > .01)
    stopped = next(row["elapsed"] for row in ctrl if not row["armed"])
    check(liftoff <= 30, "Takeoff timeout")
    radius, height = cfg["radius"], cfg["half_height"]
    finish = track[-1][1][:2]
    check(all(dist(p[:2], finish) < .02 and p[2] <= .02
              for t, p in track if t >= stopped-.20), "Unstable touchdown")
    check(len(get("request_land")) == 1, "Missing or repeated land command")
    report = dict(scene=setup, simulation=True, sitl=bool(result.get("sitl")),
                  liftoff=liftoff, stopped=stopped)
    if plan is None:
        plan, _ = arena.load(**setup)
    gates, columns = plan["gates"], plan["pillars"]
    check(stopped <= 120, "Race time exceeded")
    check(len(get("pass")) == 6 and [r["direction"] for r in get("turn")] == ["west", "east"],
          "Missing gate or turn")
    passed, sections = [], []
    for i, gate in enumerate(gates):
        angle = gate["yaw"] + (pi if i in (2, 3) else 0.)
        c, s, kind = cos(angle), sin(angle), gate["kind"]

        def local(p):
            dx, dy = p[0]-gate["x"], p[1]-gate["y"]
            return dx*c+dy*s, dy*c-dx*s, p[2]-gate["z"]

        def clearance(u, h):
            # Conservative projected rectangle including the protective cage.
            a, b = abs(u)+radius, abs(h)+height
            if kind == "blue":
                return .35-max(a, b)
            arc = .35-hypot(a, b)
            return min(arc, -h-height) if kind == "green" else arc

        def fits(u, h):
            return clearance(u, h) >= 0.

        # Check the path against the actual layout independently of estimated gate poses.
        # An earlier out-of-sequence crossing must be repeated to count.
        after = passed[-1][2] if passed else 0.
        segment = [(stamp, p) for stamp, p in track if stamp >= after]
        t = transit(segment, local, .03+radius, fits)
        check(t is not None and t > after, "Gate order or clearance")
        window = []
        for stamp, point in segment:
            if stamp >= t:
                break
            d, u, h = local(point)
            if d < -.03-radius:
                window.clear()
            elif abs(d) <= .03+radius:
                window.append((clearance(u, h), stamp, u, h))
        check(window, "No samples in gate")
        gap, when, left, up = min(window)
        sections.append(dict(time=when, u=left, h=up, gap=gap))
        item = get("pass")[i]
        check(item["gate"] == i+1 and item["kind"] == kind, "Gate identification")
        passed.append((i+1, kind, t))
        for _, p in track:
            d, u, h = local(p)
            if abs(d) <= .03+radius and abs(u) <= .45+radius:
                check(fits(u, h), "Potential gate contact G"+str(i+1))
    check(dist(finish, plan["public"]["finish"])+cfg["gear_radius"] <= .4, "Landing outside F")
    points = score(passed, stopped_at=stopped, valid_landing=True)
    report.update(crossings=passed)
    ceiling = 3.
    field = dict(columns=columns, gates=gates, radius=radius, half_height=height,
                 sections=sections, public=plan["public"])
    for t, p in track:
        check(radius <= min(p[0], p[1], 5-p[0], 5-p[1]) and 0 <= p[2] <= ceiling,
              "Field boundary at "+str(t))
        for x, y in columns:
            check(hypot(max(0, abs(p[0]-x)-.1), max(0, abs(p[1]-y)-.1)) > radius,
                  "Column contact at "+str(t))
    report.update(estimate=points, max_height=max(p[2] for _, p in track))
    write_replay(directory, report, trace, events, field)
    return report

def write_replay(directory, report, trace, events, field):
    path = Path(__file__).with_name("replay.html.in")
    data = dict(report=report, field=field, events=[r for r in events if "time" in r])
    data["track"] = [[round(s["time"], 3), *(round(x, 4) for x in s["pose"]), s["state"]]
                     for s in trace]
    blob = json.dumps(data, allow_nan=False, ensure_ascii=False).replace("<", "\\u003c")
    (directory/"replay.html").write_text(path.read_text(encoding="utf-8").replace(
        "__FLIGHT_DATA__", blob), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--fault", default="none")
    args = parser.parse_args()
    try:
        summary = verify(args.directory, args.fault)
    except (ValueError, FileNotFoundError, StopIteration, IndexError) as exc:
        raise SystemExit("仿真未通过复核，请查看 " + str(args.directory/"launch.log") + "  " + str(exc))
    (args.directory/"review.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False))
    print("本地仿真复核通过", json.dumps(summary, ensure_ascii=False))
    if args.fault == "none":
        print("轨迹回放", args.directory/"replay.html")
