#!/usr/bin/env python3
import json, math, os, re, subprocess, sys, time
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

TOPIC = "/lidar"
MAV_URL = "udpin:0.0.0.0:14560"
BINS = 72
INC = 5.0
MIN_CM = 10
MAX_CM = 1200
NONE_CM = MAX_CM + 1


def pick(d, *names, default=None):
    for n in names:
        if n in d:
            return d[n]
    return default


def to_bins(ranges, amin, step, rmin, rmax):
    bins = [NONE_CM] * BINS
    for k, r in enumerate(ranges):
        try:
            r = float(r)
        except (TypeError, ValueError):
            continue
        if r != r or r <= rmin or r >= rmax:
            continue
        a = amin + k * step
        cw = (-math.degrees(a)) % 360.0
        b = int(round(cw / INC)) % BINS
        cm = int(min(max(r * 100.0, MIN_CM), MAX_CM))
        if cm < bins[b]:
            bins[b] = cm
    return bins


def fix_json(text):
    text = re.sub(r'(?<![\w"])-inf(?![\w"])', '"-Infinity"', text)
    text = re.sub(r'(?<![\w"-])inf(?![\w"])', '"Infinity"', text)
    text = re.sub(r'(?<![\w"])nan(?![\w"])', '"NaN"', text)
    return text


def scans():
    cmd = ["gz", "topic", "-e", "-t", TOPIC, "--json-output"]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    dec = json.JSONDecoder()
    buf = ""
    for line in proc.stdout:
        buf += line
        while True:
            s = buf.lstrip()
            if not s:
                buf = ""
                break
            if s[0] != "{":
                nl = s.find("\n")
                if nl < 0:
                    buf = s
                    break
                print("gz:", s[:nl].strip(), flush=True)
                buf = s[nl + 1:]
                continue
            s = fix_json(s)
            try:
                obj, end = dec.raw_decode(s)
            except ValueError:
                buf = s
                break
            buf = s[end:]
            yield obj
    proc.wait()


def main():
    print("lidar_bridge: czekam na MAVLink na", MAV_URL, flush=True)
    m = mavutil.mavlink_connection(MAV_URL, source_system=1, source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER)
    m.wait_heartbeat()
    print("lidar_bridge: polaczono z autopilotem, system", m.target_system, flush=True)
    t_hb = 0.0
    t_log = 0.0
    n = 0
    for scan in scans():
        ranges = pick(scan, "ranges", default=[])
        if not ranges:
            continue
        amin = float(pick(scan, "angleMin", "angle_min", default=-math.pi))
        amax = float(pick(scan, "angleMax", "angle_max", default=math.pi))
        step = pick(scan, "angleStep", "angle_step")
        step = float(step) if step else (amax - amin) / max(len(ranges) - 1, 1)
        rmin = float(pick(scan, "rangeMin", "range_min", default=0.05))
        rmax = float(pick(scan, "rangeMax", "range_max", default=12.0))
        bins = to_bins(ranges, amin, step, rmin, rmax)
        with open("/tmp/lidar_bins.tmp", "w") as f:
            json.dump(bins, f)
        os.replace("/tmp/lidar_bins.tmp", "/tmp/lidar_bins.json")
        now = time.time()
        if now - t_hb > 1.0:
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            t_hb = now
        m.mav.obstacle_distance_send(int(now * 1e6), mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER, bins,
                                     int(INC), MIN_CM, MAX_CM, 0.0, 0.0, mavutil.mavlink.MAV_FRAME_BODY_FRD)
        n += 1
        if now - t_log > 3.0:
            near = min(bins)
            where = bins.index(near) * INC
            if near >= NONE_CM:
                print("lidar_bridge: wyslano %d skanow, brak przeszkod w zasiegu" % n, flush=True)
            else:
                print("lidar_bridge: wyslano %d skanow, najblizej %.2f m, kat %.0f st (zgodnie z zegarem od przodu)" % (n, near / 100.0, where), flush=True)
            t_log = now
    print("lidar_bridge: strumien z gz sie skonczyl, sprawdz czy dziala Gazebo i temat", TOPIC, flush=True)
    sys.exit(1)


if __name__ == "__main__":
    main()
