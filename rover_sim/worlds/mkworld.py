#!/usr/bin/env python3
"""Write worlds/donkey_track.sdf: an oval with two white boundary lines."""
import math
from pathlib import Path

STRAIGHT = 6.0      # length of each straight [m]
RADIUS = 2.5        # centreline radius of the bends [m]
WIDTH = 1.2         # distance between the two lines [m]
LINE_WIDTH = 0.05   # [m]
ARC_STEPS = 36      # segments per half circle
NAME = "donkey_track"


def outline(offset):
    """Closed polyline at `offset` from the centreline (+ is outwards)."""
    r = RADIUS + offset
    half = STRAIGHT / 2
    pts = []
    for cx, start in ((half, -math.pi / 2), (-half, math.pi / 2)):
        for i in range(ARC_STEPS + 1):
            a = start + math.pi * i / ARC_STEPS
            pts.append((cx + r * math.cos(a), RADIUS + r * math.sin(a)))
    return pts


def segment(name, p, q):
    dx, dy = q[0] - p[0], q[1] - p[1]
    x, y = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
    # slightly longer than the chord so joints have no gaps
    length = math.hypot(dx, dy) + 0.01
    return f"""        <visual name="{name}">
          <pose>{x:.4f} {y:.4f} 0.002 0 0 {math.atan2(dy, dx):.4f}</pose>
          <geometry><box><size>{length:.4f} {LINE_WIDTH} 0.002</size></box></geometry>
          <material>
            <ambient>1 1 1 1</ambient>
            <diffuse>1 1 1 1</diffuse>
          </material>
        </visual>
"""


def lines():
    out = []
    for side, offset in (("inner", -WIDTH / 2), ("outer", WIDTH / 2)):
        pts = outline(offset)
        for i, (p, q) in enumerate(zip(pts, pts[1:] + pts[:1])):
            out.append(segment(f"{side}_{i}", p, q))
    return "".join(out)


def world():
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="{NAME}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="asphalt">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material>
            <ambient>0.2 0.2 0.2 1</ambient>
            <diffuse>0.2 0.2 0.2 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- visual only: flat paint, the lidar scans well above it -->
    <model name="track_lines">
      <static>true</static>
      <link name="link">
{lines()}      </link>
    </model>

    <include>
      <uri>model://donkey_ardu</uri>
      <pose>0 0 0.04 0 0 0</pose>
    </include>
  </world>
</sdf>
"""


if __name__ == "__main__":
    path = Path(__file__).resolve().parents[1] / "worlds" / f"{NAME}.sdf"
    path.write_text(world())
    print(path)
