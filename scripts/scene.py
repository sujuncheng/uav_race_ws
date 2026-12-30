#!/usr/bin/env python3
"""Generate a self-contained run directory. Gazebo and the sensor fixture use its same plan."""
import argparse
import json
import math
from pathlib import Path
import shutil
import sys
from xml.etree import ElementTree as ET

import cv2
import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1] / "src/race_mission"
sys.path.insert(0, str(PACKAGE / "src"))
from race_mission import arena


def tag(parent, tagname, text=None, **attrs):
    child = ET.SubElement(parent, tagname, attrs)
    if text is not None:
        child.text = str(text)
    return child


def values(*numbers):
    return " ".join("%.12g" % v for v in numbers)


def model(world, name, x, y, z=0., yaw=0., moving=False):
    m = tag(world, "model", name=name)
    tag(m, "pose", values(x, y, z, 0, 0, yaw))
    tag(m, "static", "false" if moving else "true")
    link = tag(m, "link", name="body")
    if moving:
        tag(link, "kinematic", "true")
        tag(link, "gravity", "false")
    return link


def part(link, name, xyz, color, *, size=None, mesh=None, scale=(1, 1, 1), solid=True):
    """Walls, posts and legs use identical box dimensions in the GUI and ODE."""
    for kind in (("collision", "visual") if solid else ("visual",)):
        item = tag(link, kind, name=name+"_"+kind)
        tag(item, "pose", values(*xyz, 0, 0, 0))
        geometry = tag(item, "geometry")
        if mesh:
            node = tag(geometry, "mesh")
            tag(node, "uri", mesh.as_uri())
            tag(node, "scale", values(*scale))
        else:
            if min(size) <= 0:
                raise ValueError(name+" 尺寸应为正数")
            tag(tag(geometry, "box"), "size", values(*size))
        if kind == "collision":
            continue
        material = tag(item, "material")
        if isinstance(color, str):
            script = tag(material, "script")
            tag(script, "uri", (mesh.parent/"materials").as_uri())
            tag(script, "uri", (mesh.parent/"textures").as_uri())
            tag(script, "name", "V9/"+color)
        else:
            tag(material, "ambient", values(*color, 1))
            tag(material, "diffuse", values(*(.70*c for c in color), 1))


def decal(link, key, width, height, image, assets):
    if not cv2.imwrite(str(assets/"textures"/(key+".png")), image):
        raise OSError("Cannot write texture " + key)
    with (assets/"materials"/"field.material").open("a") as fp:
        fp.write("""material V9/%s
{
  technique
  {
    pass
    {
      lighting off
      cull_hardware none
      cull_software none
      texture_unit
      {
        texture %s.png
        tex_address_mode clamp
        filtering anisotropic
        max_anisotropy 8
      }
    }
  }
}
""" % (key, key))
    part(link, key, (0, 0, height), key, mesh=assets/"tile.dae", scale=(width, width, 1), solid=False)


def carpet(plan):
    """9 by 9 tiles, 600 mm pitch. The inside edge of the tape bounds [0,5]^2."""
    mat = np.full((2160, 2160, 3), (234, 228, 216), np.uint8)

    def xy(x, y):
        return round(80+400*x), round(2080-400*y)

    pub = plan["public"]
    pads = [("start", "S", 160, (209, 103, 29)), ("finish", "F", 160, (21, 122, 228))]
    for n in range(0, 2160, 240):
        cv2.line(mat, (n, 0), (n, 2159), (176, 165, 148), 2)
        cv2.line(mat, (0, n), (2159, n), (176, 165, 148), 2)
    for edge in range(4):
        mat[60:80, 60:2100] = (56, 43, 28)
        for i in range(65, 2080, 52):
            cv2.fillConvexPoly(mat, np.int32([(i, 60), (i+26, 60), (i+11, 79), (i-15, 79)]),
                               (29, 192, 247))
        mat = cv2.rotate(mat, cv2.ROTATE_90_CLOCKWISE)
    for key, letter, radius, color in pads:
        x, y = xy(*pub[key])
        cv2.circle(mat, (x, y), radius, color, -1, cv2.LINE_AA)
        cv2.circle(mat, (x, y), radius-13, (250, 250, 250), 3, cv2.LINE_AA)
        font = cv2.FONT_HERSHEY_DUPLEX
        scale = radius / 27
        (w, h), _ = cv2.getTextSize(letter, font, scale, 10)
        cv2.putText(mat, letter, (x-w//2, y+h//2), font, scale, (255, 255, 255), 10, cv2.LINE_AA)
    return mat


def ring(path, green):
    """One static STL for both ODE and rendering, extruded 60 mm along local +X."""
    import struct
    triangles = []

    def quad(a, b, c, d):
        triangles.extend(((a, b, c), (a, c, d)))

    # Polygon midpoint error < 0.25 mm. Tangent inner edges preserve 350 mm clearance.
    n = 96
    inside = .35 / math.cos(math.pi/n)

    def edge(i):
        a = math.tau*i/n
        return [(x, r*math.cos(a), r*math.sin(a))
                for x in (-.03, .03) for r in (inside, .45)]

    for i in range(n):
        a, b, c, d = edge(i)
        e, f, g, h = edge(i+1)
        quad(c, d, h, g)
        quad(e, f, b, a)
        quad(b, f, h, d)
        if green and i < n//2:
            triangles.extend((((.03, 0, 0), c, g), ((-.03, 0, 0), e, a)))
        else:
            quad(e, a, c, g)
    if green:  # flat lower edge of the filled top half
        a, _, c, _ = edge(0)
        e, _, g, _ = edge(n//2)
        quad(e, a, c, g)
    with path.open("wb") as stream:
        stream.write(struct.pack("<80sI", b"V9", len(triangles)))
        for a, b, c in np.asarray(triangles):
            normal = np.cross(b-a, c-a)
            normal /= np.linalg.norm(normal)
            stream.write(struct.pack("<12fH", *normal, *a, *b, *c, 0))


def objects(world, plan, assets, run):
    colors = {"red": (.90, .05, .07), "green": (.01, .60, .22), "blue": (.03, .18, .92)}
    ring(assets/"red.stl", False)
    ring(assets/"green.stl", True)
    for i, gate in enumerate(plan["gates"]):
        color = colors[gate["kind"]]
        z = gate["z"]
        yaw = gate["yaw"] + (math.pi if i in (2, 3) else 0.)
        link = model(world, "G%d" % (i+1), gate["x"], gate["y"], z, yaw)
        square = gate["kind"] == "blue"
        if square:
            for k, s in enumerate((-1, 1)):
                part(link, "bar%d" % k, (0, 0, s*.4), color, size=(.06, .90, .10))
                part(link, "edge%d" % k, (0, s*.4, 0), color, size=(.06, .10, .70))
        else:
            part(link, "band", (0, 0, 0), color, mesh=assets/(gate["kind"]+".stl"))
        leg = z - (.45 if square else math.sqrt(.45**2-.25**2))
        for k, y in enumerate((-.25, .25)):
            part(link, "leg%d" % k, (0, y, leg/2-z), (.20, .25, .30), size=(.03, .03, leg))
            part(link, "foot%d" % k, (0, y, .01-z), (.10, .14, .18), size=(.32, .07, .02))


def generate(directory, plan, base):
    run = Path(directory).resolve()
    tree = ET.parse(base)
    world = tree.find("world")
    if world is None:
        raise ValueError("基础 world 中缺少 <world>")
    assets = run/"assets"
    for part_dir in ("textures", "materials"):
        (assets/part_dir).mkdir(parents=True)
    shutil.copyfile(PACKAGE/"worlds/tile.dae", assets/"tile.dae")
    decal(model(world, "field_mat", 2.5, 2.5), "carpet", 5.4, 0., carpet(plan), assets)
    for i, (x, y) in enumerate(plan["pillars"], 1):
        link = model(world, "T%d" % i, x, y)
        part(link, "post", (0, 0, .90), (.21, .30, .39), size=(.2, .2, 1.8))
    objects(world, plan, assets, run)
    names = [m.get("name") for m in world.findall("model")]
    if len(set(names)) != len(names):
        raise ValueError("基础 world 存在同名模型")
    # Use readable XML for direct inspection of each generated model.
    from xml.dom import minidom
    xml = minidom.parseString(ET.tostring(tree.getroot(), encoding="utf-8"))
    lines = xml.toprettyxml(indent="  ", encoding="utf-8").splitlines()
    (run/"race.world").write_bytes(b"\n".join(row for row in lines if row.strip())+b"\n")
    # Plan stays in the fixture. The mission receives only public map and calibration data.
    (run/"scene.json").write_text(json.dumps(plan, indent=2, allow_nan=False)+"\n")
    (run/"public.yaml").write_text(yaml.safe_dump(arena.flight_parameters(plan), sort_keys=False))
    (run/"spawn.txt").write_text(values(*plan["public"]["start"])+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--objects", type=Path)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--layout")
    args = parser.parse_args()
    try:
        plan, base = arena.load(args.config, args.objects, args.layout, args.seed)
        generate(args.directory, plan, base)
        print("生成场地", args.directory/"race.world", " 方案", plan["layout"], "种子", plan["seed"])
    except (ValueError, TypeError, KeyError, OSError, ET.ParseError, yaml.YAMLError) as e:
        sys.exit("场地生成失败  " + str(e))
