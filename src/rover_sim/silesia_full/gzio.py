import os, subprocess, sys, threading, time
import numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.boolean_pb2 import Boolean

HERE = os.path.dirname(os.path.abspath(__file__))
DT = 0.2


class Gz:
    def __init__(self, gui=False, swiat="silesia_okrazenie"):
        env = dict(os.environ, GZ_SIM_RESOURCE_PATH=HERE + "/models", GZ_PARTITION=os.environ.get("GZ_PARTITION", "okr"))
        os.environ["GZ_PARTITION"] = env["GZ_PARTITION"]
        cmd = ["gz", "sim", "-s", "--headless-rendering", "-v", "2", HERE + "/worlds/%s.sdf" % swiat]
        self.log = open(HERE + "/gz.log", "w")
        self.p = subprocess.Popen(cmd, env=env, stdout=self.log, stderr=subprocess.STDOUT)
        # cv2 from pip points Qt at its own plugins, which crashes the Gazebo window
        gui_env = {k: v for k, v in env.items() if not (k.startswith("QT_") and "cv2" in v)}
        self.gui = subprocess.Popen(["gz", "sim", "-g"], env=gui_env) if gui else None
        self.node = Node()
        self.img = {}
        self.cv = threading.Condition()
        for topic in ("/oak/image", "/oak/depth_image", "/zewn", "/oakhd"):
            self.node.subscribe(Image, topic, lambda m, t=topic: self.on(t, m))
        self.node.subscribe(LaserScan, "/lidar", self.on_scan)
        self.sectors = np.full(8, np.inf)
        self.steps = 0

    def on(self, topic, m):
        with self.cv:
            self.img[topic] = (m.header.stamp.sec + m.header.stamp.nsec * 1e-9, m.width, m.height, bytes(m.data))
            self.cv.notify_all()

    def on_scan(self, m):
        r = np.array(m.ranges)
        a = m.angle_min + np.arange(len(r)) * m.angle_step
        k = np.round(a / (np.pi / 4)).astype(int) % 8
        r = np.where(np.isfinite(r), r, np.inf)
        self.sectors = np.array([r[k == s].min() for s in range(8)])

    def request(self, service, msg, typ):
        for _ in range(100):
            ok, res = self.node.request("/world/silesia/" + service, msg, typ, Boolean, 3000)
            if ok:
                return True
            time.sleep(0.2)
        raise RuntimeError("gz nie odpowiada: " + service)

    def step(self, x, y, yaw):
        p = Pose()
        p.name = "auto"
        p.position.x, p.position.y, p.position.z = float(x), float(y), 0.0
        p.orientation.z, p.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
        self.request("set_pose", p, Pose)
        c = WorldControl()
        c.pause = True
        c.multi_step = int(round(DT / 0.01))
        self.request("control", c, WorldControl)
        self.steps += 1
        want = self.steps * DT - 0.05
        end = time.time() + 30
        with self.cv:
            while not all(t in self.img and self.img[t][0] >= want for t in ("/oak/image", "/oak/depth_image", "/zewn", "/oakhd")):
                self.cv.wait(0.5)
                if time.time() > end:
                    raise RuntimeError("brak obrazu: %s (chce %.2f)" % ({k: v[0] for k, v in self.img.items()}, want))

        def rgb(t):
            _, w, h, d = self.img[t]
            return np.frombuffer(d, np.uint8).reshape(h, w, 3)[:, :, ::-1].copy()
        _, wd, ht, d = self.img["/oak/depth_image"]
        return rgb("/oak/image"), np.frombuffer(d, np.float32).reshape(ht, wd).copy(), rgb("/zewn"), rgb("/oakhd")

    def close(self):
        for p in (self.gui, self.p):
            if p:
                p.terminate()
                try:
                    p.wait(10)
                except subprocess.TimeoutExpired:
                    p.kill()
