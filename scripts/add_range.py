#!/usr/bin/env python3
"""Make a per-run Iris copy with a downward laser. Do not edit PX4 sources."""
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import yaml

tree = ET.parse(sys.argv[1])
link = tree.find("./model/link[@name='base_link']")
if link is None:
    raise SystemExit("Iris base_link missing")
# Stock Iris props span nearly 0.7 m. Keep motor dynamics and inertias, but use
# the mission's protected cross-section for contacts in this run's SDF only.
cfg = Path(__file__).resolve().parents[1]/"src/race_mission/config/vehicle.example.yaml"
size = yaml.safe_load(cfg.read_text())["mission"]
radius = size["radius"]
scale = radius / .39
gear = 1.40*size.get("gear_radius", radius*.82)
footprint = link.find("collision/geometry/box/size")
mesh = link.find("visual/geometry/mesh/scale")
if footprint is None or mesh is None:
    raise SystemExit("Expected a PX4 Iris body box and mesh")
footprint.text = f"{gear} {gear} 0.11"
mesh.text = f"{scale} {scale} {scale}"
link.append(ET.fromstring(f"""
<collision name="guard">
  <geometry><cylinder><radius>{radius}</radius><length>0.074</length></cylinder></geometry>
</collision>"""))
for rotor in tree.findall("./model/link"):
    if not rotor.get("name").startswith("rotor_"):
        continue
    # The rotor force acts on the original motor link. A fixed scaled prop
    # visual on the body avoids changing the rotor lever arm or inertia.
    visual = rotor.find("visual")
    rotor.remove(visual)
    for collision in rotor.findall("collision"):
        rotor.remove(collision)
    visual.find("pose").text = " ".join(str(scale*float(v)) for v in rotor.findtext("pose").split())
    visual.find("geometry/mesh/scale").text = f"{scale} {scale} {scale}"
    link.append(visual)
link.append(ET.fromstring("""
<sensor name="height_agl" type="ray">
  <pose>0.09 0 -0.042 1.570796327 1.570796327 0</pose>
  <update_rate>50</update_rate>
  <always_on>true</always_on>
  <ray>
    <scan><horizontal><samples>15</samples><resolution>1</resolution>
      <min_angle>-0.44</min_angle><max_angle>0.44</max_angle></horizontal></scan>
    <range><min>0.003</min><max>6</max><resolution>0.001</resolution></range>
  </ray>
  <plugin name="v9_floor_range" filename="libgazebo_ros_laser.so">
    <robotNamespace>/</robotNamespace>
    <topicName>/v9/floor_scan</topicName><frameName>floor_laser</frameName>
    <updateRate>50</updateRate>
    <gaussianNoise>0.0003</gaussianNoise><alwaysOn>true</alwaysOn>
  </plugin>
</sensor>"""))
# The lidar is integrated into the simulated airframe. Retain its inertia
# at the vehicle reference point. Only the optical centre and visual move.
# An off-axis rigid accessory otherwise changes the stock Iris dynamics.
source = Path(sys.argv[1]).resolve().parent.parent/"lidar"/"model.sdf"
lidar = ET.parse(source).find("model")
if lidar is None or lidar.find("./link[@name='link']") is None:
    raise SystemExit("PX4 lidar model or link missing")
lidar.set("name", "lidar0")
ray = lidar.find("./link/sensor[@type='ray']/pose")
if ray is None:
    raise SystemExit("PX4 downward range sensor missing")
ray.text = "0.28 0 0.22 0 1.57079633 0"
visual = lidar.find("./link/visual")
if visual is not None:
    pose = visual.find("pose")
    if pose is None:
        pose = ET.SubElement(visual, "pose")
    # Show the sensor on the body, hide the virtual ranging ray in the GUI.
    pose.text = "0 0 0.025 0 0 0"
show = lidar.find("./link/sensor/visualize")
if show is not None:
    show.text = "false"

model = tree.find("./model")
model.append(lidar)
model.append(ET.fromstring("""
<joint name="lidar0_joint" type="fixed">
  <parent>base_link</parent>
  <child>lidar0::link</child>
</joint>"""))
tree.write(sys.argv[2], encoding="utf-8", xml_declaration=True)
