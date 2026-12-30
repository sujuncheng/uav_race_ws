"""Resolve the local field once per run. This file is never imported by flight nodes."""
import math
from pathlib import Path

import yaml


def default_config():
    pkg = Path(__file__).resolve().parents[2]
    if not (pkg / "config/simulation.yaml").is_file():  # Catkin install space
        import rospkg
        pkg = Path(rospkg.RosPack().get_path("race_mission"))
    return pkg / "config/simulation.yaml"


class _Loader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError("YAML 有重复的字段，行号 %d" % (node.start_mark.line+1))
        return result


def read(path):
    data = yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader)
    if not isinstance(data, dict):
        raise ValueError("需要 YAML 映射 " + str(path))
    return data


def keys(value, expected, key):
    if not isinstance(value, dict) or set(value) != set(expected):
        raise ValueError(key + " 需要且只允许字段 " + ", ".join(expected))
    return value


def number(value, name, low, high):
    if type(value) not in (float, int) or not low <= value <= high or not math.isfinite(value):
        raise ValueError(f"{name} 应在 [{low}, {high}] 范围内")
    return float(value)


def xy(value, name, radius):
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError(name + " 应为 [x, y]")
    return [number(v, name, radius, 5.-radius) for v in value]


def prepare(config, objects, seed):
    path = Path(config or default_config()).expanduser().resolve()
    cfg = read(path)
    seed = cfg["seed"] if seed is None else seed
    if type(seed) is not int or not 0 <= seed <= 2147483647:
        raise ValueError("seed 应为 0～2147483647 的整数")
    world = (path.parent / cfg["base_world"]).resolve()
    file = Path(objects).expanduser().resolve() if objects else None
    return cfg, path.parent, world, file, seed


def validate_columns(columns):
    for i, (x, y) in enumerate(columns):
        xy([x, y], f"T{i+1}", .1)
        for j, (u, v) in enumerate(columns[:i]):
            if max(abs(x-u), abs(y-v)) < .2-1e-9:
                raise ValueError(f"T{i+1} 和 T{j+1} 重叠")


def load(config=None, objects=None, layout=None, seed=None):
    import random
    cfg, root, world, path, seed = prepare(config, objects, seed)
    keys(cfg, ("base_world", "seed", "layout", "layouts", "start", "finish"), "simulation")
    layout = cfg["layout"] if layout is None else layout
    if layout not in ("A", "B", "C"):
        raise ValueError("布局应为 A、B 或 C")
    keys(cfg["layouts"], ["A", "B", "C"], "layouts")
    obj = read(path or root/cfg["layouts"][layout])
    keys(obj, ("gates", "pillars"), "objects")
    public = {name: xy(cfg[name], name, .40) for name in ("start", "finish")}
    names = ["G%d" % i for i in range(1, 7)]
    rows = keys(obj["gates"], names, "gates")
    gates = []
    for name in names:
        g = keys(rows[name], ("kind", "center", "yaw_deg"), name)
        if not isinstance(g["center"], list) or len(g["center"]) != 3:
            raise ValueError(name+".center 应为 [x, y, z]")
        x, y = xy(g["center"][:2], name, 0.)
        z = number(g["center"][2], name+".z", 1.2, 1.7)
        yaw = math.radians(number(g["yaw_deg"], name+".yaw_deg", -30., 30.))
        gates.append(dict(kind=g["kind"], x=x, y=y, z=z, yaw=yaw))
    if sorted(g["kind"] for g in gates) != ["blue", "blue", "green", "red", "red", "red"]:
        raise ValueError("必须有 3 个 red、2 个 blue 和 1 个 green")
    columns = keys(obj["pillars"], ("T1", "T2"), "pillars")
    pillars = [xy(columns[k], k, .10) for k in ("T1", "T2")]
    if seed:
        rng = random.Random(seed)
        jitter(gates, rng)
        pillars = [[x+rng.uniform(-.06, .06), y+rng.uniform(-.06, .06)] for x, y in pillars]
    validate_columns(pillars)
    for i, g in enumerate(gates):
        c, s = math.cos(g["yaw"]), math.sin(g["yaw"])
        # Project the full 900 x 60 mm strip onto the field axes.
        dx, dy = .03*c+.45*abs(s), .45*c+.03*abs(s)
        if not (dx <= g["x"] <= 5-dx and dy <= g["y"] <= 5-dy):
            raise ValueError(f"G{i+1} 门框越出净场")
        for j, (x, y) in enumerate(pillars):
            a, b = x-g["x"], y-g["y"]
            pad = .1*(c+abs(s))
            if (abs(a) < dx+.10 and abs(b) < dy+.10 and
                    abs(a*c+b*s) < .03+pad and abs(b*c-a*s) < .45+pad):
                raise ValueError(f"T{j+1} 挡住了 G{i+1}")
    for i in (0, 2, 4):
        a, b = gates[i:i+2]
        if (a["x"]-b["x"])*(1 if i == 2 else -1) <= 0:
            raise ValueError(f"请核对 G{i+1}、G{i+2} 的穿越顺序")
        if i and min(a["y"], b["y"]) <= max(g["y"] for g in gates[i-2:i]):
            raise ValueError("航段必须自南向北排列")
    return dict(public=public, layout=layout, seed=seed, gates=gates, pillars=pillars), world


def jitter(gates, rng):
    kinds = [g["kind"] for g in gates]
    rng.shuffle(kinds)
    for gate, kind in zip(gates, kinds):
        gate.update(x=gate["x"]+rng.uniform(-.14, .14),
                    y=gate["y"]+rng.uniform(-.12, .12),
                    z=rng.uniform(1.2, 1.7), yaw=rng.uniform(-math.pi/6, math.pi/6),
                    kind=kind)


def flight_parameters(plan):
    return dict(mission=dict(field=plan["public"]), sensors=dict(field_start=plan["public"]["start"]))
