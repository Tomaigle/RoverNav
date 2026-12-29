#!/usr/bin/env python3
"""Write worlds/donkey_track.sdf: a closed track with two white boundary lines."""

import math
from pathlib import Path

# Centreline corners (x, y), driven counter-clockwise; each is rounded to RADIUS.
# The rover starts at (0, 0) facing +x, on the first straight.
# A side must fit the bends at both ends: at least 2 * RADIUS between two 90 degree
# corners, about 1.0 m between two 45 degree corners.
CORNERS = [
    (-7, 0),
    (8, 0),
    (8, 3),  # 45 degree kink
    (10, 5),
    (10, 10.5),
    (5, 10.5),
    (5, 5.5),  # slot down and back up
    (2, 5.5),
    (2, 10.5),
    (-1.5, 10.5),
    (-1.5, 7),  # second, tighter pair of bends
    (-4.2, 7),
    (-4.2, 9.6),
    (-7, 9.6),
    (-7, 6.5),  # chicane on the way home
    (-5.5, 5),
    (-5.5, 3.5),
    (-7, 2),
]
RADIUS = 1.2  # centreline radius of the bends [m]
WIDTH = 1.2  # distance between the two lines [m]
LINE_WIDTH = 0.05  # [m]
ARC_STEP = 0.1  # max angle per arc segment [rad]
NAME = "donkey_track"

# posts on the track (x, y), about 0.3 m off the centreline, alternating sides
OBSTACLES = [(9.0, 4.3), (3.5, 5.8), (-1.2, 8.8), (-4.5, 8.3), (-5.8, 4.2)]
POST_RADIUS = 0.08  # [m]
POST_HEIGHT = 0.5  # tall enough for the lidar [m]
# stop points (x, y) on the centreline: orange line, red pillar, yellow zone before
STOPS = [(5.0, 0.0), (10.0, 9.0)]
CAR_LENGTH = 0.4  # length of the sim car [m]; check against donkey_ardu
ZONE_LENGTH = 2.5 * CAR_LENGTH  # yellow stopping zone, along the track [m]
SIGN_OFFSET = 1.0  # pillar distance right of the centreline [m]


def centreline():
    """Closed list of (x, y, heading) along the rounded polygon."""
    pts = []
    n = len(CORNERS)
    for i in range(n):
        prev, cur, nxt = CORNERS[i - 1], CORNERS[i], CORNERS[(i + 1) % n]
        h_in = math.atan2(cur[1] - prev[1], cur[0] - prev[0])
        h_out = math.atan2(nxt[1] - cur[1], nxt[0] - cur[0])
        turn = math.atan2(math.sin(h_out - h_in), math.cos(h_out - h_in))
        side = math.copysign(1, turn)  # +1 left, -1 right
        cut = RADIUS * math.tan(abs(turn) / 2)  # corner to arc start
        sx = cur[0] - cut * math.cos(h_in)
        sy = cur[1] - cut * math.sin(h_in)
        cx = sx - side * RADIUS * math.sin(h_in)
        cy = sy + side * RADIUS * math.cos(h_in)
        steps = math.ceil(abs(turn) / ARC_STEP)
        for k in range(steps + 1):
            h = h_in + turn * k / steps
            pts.append(
                (cx + side * RADIUS * math.sin(h), cy - side * RADIUS * math.cos(h), h)
            )
    return pts


def outline(offset):
    """Closed polyline at `offset` from the centreline (+ is outwards)."""
    return [
        (x + offset * math.sin(h), y - offset * math.cos(h)) for x, y, h in centreline()
    ]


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
            if math.dist(p, q) > 1e-6:
                out.append(segment(f"{side}_{i}", p, q))
    return "".join(out)


def posts():
    geom = (
        f"<geometry><cylinder><radius>{POST_RADIUS}</radius>"
        f"<length>{POST_HEIGHT}</length></cylinder></geometry>"
    )
    return "".join(
        f"""
    <model name="post_{i}">
      <static>true</static>
      <pose>{x} {y} {POST_HEIGHT / 2} 0 0 0</pose>
      <link name="link">
        <collision name="collision">{geom}</collision>
        <visual name="visual">{geom}
          <material><ambient>0 0.1 0.8 1</ambient><diffuse>0 0.1 0.8 1</diffuse></material>
        </visual>
      </link>
    </model>
"""
        for i, (x, y) in enumerate(OBSTACLES)
    )


def vertices():
    """Centreline as (s, x, y) vertices, s = distance driven from the first one."""
    pts = [(x, y) for x, y, _ in centreline()]
    out = [(0.0, *pts[0])]
    for p, q in zip(pts, pts[1:] + pts[:1]):
        d = math.dist(p, q)
        if d > 1e-6:
            out.append((out[-1][0] + d, *q))
    return out


def point_at(s):
    """(x, y, heading) at distance s along the closed track."""
    verts = vertices()
    s %= verts[-1][0]
    for (s0, x0, y0), (s1, x1, y1) in zip(verts, verts[1:]):
        if s <= s1:
            t = (s - s0) / (s1 - s0)
            h = math.atan2(y1 - y0, x1 - x0)
            return x0 + t * (x1 - x0), y0 + t * (y1 - y0), h
    raise ValueError(s)


def distance_of(point):
    """Distance along the track of the centreline point closest to `point`."""
    best = None
    verts = vertices()
    for (s0, x0, y0), (s1, x1, y1) in zip(verts, verts[1:]):
        dx, dy = x1 - x0, y1 - y0
        t = ((point[0] - x0) * dx + (point[1] - y0) * dy) / (dx * dx + dy * dy)
        t = min(1.0, max(0.0, t))
        d = math.dist(point, (x0 + t * dx, y0 + t * dy))
        if best is None or d < best[0]:
            best = (d, s0 + t * (s1 - s0))
    return best[1]


def zone(end):
    """Yellow paint covering the ZONE_LENGTH metres of track before `end`."""
    start = end - ZONE_LENGTH
    total = vertices()[-1][0]
    cuts = {start, end}
    for s, _, _ in vertices():
        cuts.update(c for c in (s - total, s, s + total) if start < c < end)
    cuts = sorted(cuts)
    out = []
    for i, (a, b) in enumerate(zip(cuts, cuts[1:])):
        if b - a < 1e-6:
            continue
        ax, ay, _ = point_at(a)
        bx, by, _ = point_at(b)
        yaw = math.atan2(by - ay, bx - ax)
        out.append(f"""        <visual name="zone_{i}">
          <pose>{(ax + bx) / 2:.4f} {(ay + by) / 2:.4f} 0.001 0 0 {yaw:.4f}</pose>
          <geometry><box><size>{math.hypot(bx - ax, by - ay) + 0.005:.4f} {WIDTH - LINE_WIDTH} 0.001</size></box></geometry>
          <material><ambient>1 0.85 0 1</ambient><diffuse>1 0.85 0 1</diffuse></material>
        </visual>
""")
    return "".join(out)


def stop_marks():
    geom = "<geometry><cylinder><radius>0.1</radius><length>0.8</length></cylinder></geometry>"
    out = []
    for n, stop in enumerate(STOPS, 1):
        end = distance_of(stop)
        x, y, h = point_at(end)
        sx = x + SIGN_OFFSET * math.sin(h)
        sy = y - SIGN_OFFSET * math.cos(h)
        out.append(f"""
    <model name="stop_line_{n}">
      <static>true</static>
      <link name="link">
{zone(end)}        <visual name="paint">
          <pose>{x:.4f} {y:.4f} 0.002 0 0 {h:.4f}</pose>
          <geometry><box><size>0.15 {WIDTH - LINE_WIDTH} 0.002</size></box></geometry>
          <material><ambient>1 0.4 0 1</ambient><diffuse>1 0.4 0 1</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="stop_sign_{n}">
      <static>true</static>
      <pose>{sx:.4f} {sy:.4f} 0.4 0 0 0</pose>
      <link name="link">
        <collision name="collision">{geom}</collision>
        <visual name="visual">{geom}
          <material><ambient>0.8 0 0 1</ambient><diffuse>0.8 0 0 1</diffuse></material>
        </visual>
      </link>
    </model>
""")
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

{posts()}
{stop_marks()}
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
