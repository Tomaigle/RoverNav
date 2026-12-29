#!/usr/bin/env python3
# Builds the Silesia track scaled down to the RC rover (donkey_ardu) from the assets in ../sim_silesia.
# Usage: python3 make_rc_world.py <path to src/rover_sim>
import math
import re
import sys
from pathlib import Path
import cv2
import numpy as np

SCALE = 1.2 / 10.6          # his lane width / Silesia lane width
BARRIER_HEIGHT = 0.40       # m: the lidar of the rover is about 0.29 m above ground
SIGN_SCALE = 0.25           # STOP sign: larger than SCALE, or the 640x400 camera cannot read it
SIGN_LIFT = 0.28            # m: the board has to be visible above the barriers
SRC = Path(__file__).resolve().parent.parent / "sim_silesia"

HEADER = """<?xml version="1.0"?>
<sdf version="1.9"><world name="{name}">
<physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><ambient>0.75 0.75 0.75 1</ambient><background>0.62 0.72 0.86 1</background><shadows>false</shadows></scene>
<light type="directional" name="sun"><pose>0 0 10 0 0 0</pose><diffuse>0.45 0.45 0.45 1</diffuse><specular>0 0 0 1</specular><direction>-0.3 0.2 -0.9</direction><cast_shadows>false</cast_shadows></light>
<model name="ground"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision></link></model>
"""


def main():
    out = Path(sys.argv[1])
    track = np.load(SRC / "tor.npz")
    start = int(track["START"])
    origin = track["P"][start]
    yaw = math.atan2(track["T"][start][1], track["T"][start][0])
    c, s = math.cos(yaw), math.sin(yaw)

    def place(x, y):
        dx, dy = x - origin[0], y - origin[1]
        return SCALE * (c * dx + s * dy), SCALE * (-s * dx + c * dy)

    model = out / "models" / "silesia_rc"
    model.mkdir(parents=True, exist_ok=True)
    visuals = []
    for name in ("t00", "t10", "t01", "t11"):
        image = cv2.imread(str(SRC / "models" / "tor" / (name + ".png")))
        # widen thin white paint: after scaling down it would be under 2 cm
        grey = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        thin = cv2.morphologyEx(grey, cv2.MORPH_TOPHAT, np.ones((9, 9), np.uint8))
        paint = ((thin > 40) & (hsv[:, :, 1] < 60)).astype(np.uint8)
        image[cv2.dilate(paint, np.ones((5, 5), np.uint8)) > 0] = (225, 225, 225)
        cv2.imwrite(str(model / (name + ".png")), image)
        obj = (SRC / "models" / "tor" / (name + ".obj")).read_text()
        (model / (name + ".obj")).write_text(obj)
        x, y = place(0.0, 0.0)
        visuals.append(
            f'<visual name="{name}"><pose>{x:.4f} {y:.4f} 0.001 0 0 {-yaw:.5f}</pose>'
            f'<geometry><mesh><uri>model://silesia_rc/{name}.obj</uri><scale>{SCALE:.6f} {SCALE:.6f} 1</scale></mesh></geometry>'
            f'<material><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal>'
            f'<albedo_map>model://silesia_rc/{name}.png</albedo_map><metalness>0</metalness><roughness>1</roughness>'
            f'</metal></pbr></material></visual>')
    (model / "model.config").write_text(
        '<?xml version="1.0"?><model><name>silesia_rc</name><sdf version="1.9">model.sdf</sdf></model>\n')
    (model / "model.sdf").write_text(
        '<?xml version="1.0"?><sdf version="1.9"><model name="silesia_rc"><static>true</static><link name="l">\n'
        + "\n".join(visuals) + "\n</link></model></sdf>\n")

    text = (SRC / "worlds" / "silesia_okrazenie.sdf").read_text()
    block = text[text.index('<model name="przeszkody">'):]
    block = block[:block.index("</model>")]
    parts = []
    pattern = r'<visual name="(\w+)"><pose>([^<]+)</pose><geometry><box><size>([^<]+)</size>.*?<material>(.*?)</material>'
    for name, pose, size, material in re.findall(pattern, block, re.S):
        x, y, z, roll, pitch, heading = map(float, pose.split())
        sx, sy, sz = map(float, size.split())
        if sz > 0.6:
            continue
        x, y = place(x, y)
        body = (f'<pose>{x:.4f} {y:.4f} {BARRIER_HEIGHT / 2} 0 0 {heading - yaw:.5f}</pose>'
                f'<geometry><box><size>{sx * SCALE:.4f} {sy * SCALE:.4f} {BARRIER_HEIGHT}</size></box></geometry>')
        parts.append(f'<visual name="{name}">{body}<material>{material}</material></visual>'
                     f'<collision name="{name}_c">{body}</collision>')

    sign = out / "models" / "stop_sign_rc"
    sign.mkdir(parents=True, exist_ok=True)
    for file in ("stop.obj", "stop.mtl", "stop.png"):
        (sign / file).write_bytes((SRC / "models" / "stop_sign" / file).read_bytes())
    k = SIGN_SCALE
    sdf = (SRC / "models" / "stop_sign" / "model.sdf").read_text().replace("model://stop_sign/", "model://stop_sign_rc/")
    sdf = sdf.replace('name="stop_sign"', 'name="stop_sign_rc"')
    sdf = re.sub(r"<pose>([^<]+)</pose>",
                 lambda m: "<pose>%s</pose>" % " ".join(str(float(v) * (k if i < 3 else 1)) for i, v in enumerate(m[1].split())), sdf)
    sdf = re.sub(r"<(radius|length|size)>([^<]+)</\1>",
                 lambda m: "<%s>%s</%s>" % (m[1], " ".join(str(float(v) * k) for v in m[2].split()), m[1]), sdf)
    sdf = sdf.replace("stop.obj</uri></mesh>", f"stop.obj</uri><scale>{k} {k} {k}</scale></mesh>")
    post = (f'<visual name="base"><pose>{0.04 * k} 0 {-SIGN_LIFT / 2} 0 0 0</pose><geometry><cylinder><radius>{0.03 * k}</radius>'
            f'<length>{SIGN_LIFT}</length></cylinder></geometry></visual>')
    sdf = sdf.replace("</link>", post + "</link>")
    (sign / "model.sdf").write_text(sdf)
    (sign / "model.config").write_text(
        '<?xml version="1.0"?><model><name>stop_sign_rc</name><sdf version="1.9">model.sdf</sdf></model>\n')
    signs = ""
    world = (SRC / "worlds" / "silesia_okrazenie.sdf").read_text()
    for name, pose in re.findall(r"<uri>model://stop_sign</uri><name>(\w+)</name><pose>([^<]+)</pose>", world):
        x, y, z, roll, pitch, heading = map(float, pose.split())
        x, y = place(x, y)
        signs += (f"<include><uri>model://stop_sign_rc</uri><name>{name}</name>"
                  f"<pose>{x:.4f} {y:.4f} {SIGN_LIFT + z * k:.4f} 0 0 {heading - yaw:.5f}</pose></include>\n")

    worlds = out / "worlds"
    worlds.mkdir(exist_ok=True)
    for name, barriers in (("silesia_rc_closed", parts), ("silesia_rc_open", [])):
        walls = ('<model name="barriers"><static>true</static><link name="l">' + "".join(barriers) + "</link></model>\n") if barriers else ""
        (worlds / (name + ".sdf")).write_text(
            HEADER.format(name=name) + "<include><uri>model://silesia_rc</uri></include>\n" + signs + walls
            + "<include><uri>model://donkey_ardu</uri><pose>0 0 0.04 0 0 0</pose></include>\n</world></sdf>\n")
    print("written", model, "barrier boxes:", len(parts))


if __name__ == "__main__":
    main()
