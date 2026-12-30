#!/usr/bin/env python3
# run_okrazenie.py with the new edge detector (track_edges), a browser preview and a clip of every line crossing
# jedno okrazenie w Gazebo z podgladem tego, co widza czujniki
# uzycie (Ubuntu 24.04, Gazebo Harmonic): python3 run_okrazenie.py --help [--bez-video] [--metry N]
import shutil
import argparse, math, os, subprocess, sys, time
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import algo, follow2, follow2_new, preview
follow2.Driver = follow2_new.Driver
from algo import w, Ctx, CAMX, FX, DEPTH_HALF, LEFT, RIGHT
from gzio import Gz, DT

ap = argparse.ArgumentParser(description="Okrazenie w Gazebo z wariantami testowymi")
ap.add_argument("--port", type=int, default=8766, help="port podgladu w przegladarce (0 = bez)")
ap.add_argument("--gui", action="store_true", help="pokaz okno Gazebo")
ap.add_argument("--tryb", choices=("mapa", "kamera", "drzewo"), default="kamera")
ap.add_argument("--stara-kamera", action="store_true", help="kamera bez pozniejszych poprawek")
ap.add_argument("--swiat", choices=("wyjazdy", "brak", "obie"), default="brak", help="gdzie stoja bloczki")
ap.add_argument("--miejsce", choices=("start", "porsche", "petla", "zachodni", "stop1", "stop2"), default="start")
ap.add_argument("--metry", type=float, default=None)
ap.add_argument("--predkosc", type=float, default=2.0, help="predkosc jazdy [m/s]")
ap.add_argument("--przesuniecie", type=float, default=0.0, help="boczny blad mapy [m]")
ap.add_argument("--skala", type=float, default=0.02, help="blad skali odometrii")
ap.add_argument("--dryf", type=float, default=0.1, help="dryf kursu [st/s]")
ap.add_argument("--swiatlo", type=float, default=1.0)
ap.add_argument("--szum", type=float, default=0.0)
ap.add_argument("--rozmycie", type=float, default=0.0)
ap.add_argument("--bez-astar", action="store_true")
ap.add_argument("--bez-glebi", action="store_true")
ap.add_argument("--bez-video", action="store_true")
ap.add_argument("--na-zywo", action="store_true", help="okno z podgladem kamer w trakcie jazdy")
ap.add_argument("--bez-mapy", action="store_true", help="tryb drzewo bez waypointow: po zgubieniu linii pelzanie")
ap.add_argument("--start", type=float, default=None, help="start: metry od linii startu")
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--bloczki", default=None, help="tylko model 2D: s:bok,s:bok (metry od startu przejazdu, odsuniecie od osi)")
ap.add_argument("--wariant", choices=("A", "B", "C"), default=None, help="tryb drzewo: co wiemy o torze")
ap.add_argument("--pelzanie", type=float, default=5.0, help="maksymalny dystans pelzania bez linii [m]")
ap.add_argument("--pelzanie-v", type=float, default=0.4, help="predkosc pelzania [m/s]")
ap.add_argument("--czarno", type=float, nargs=2, metavar=("OD", "ILE"), help="test: czarny obraz od OD metrow drogi przez ILE metrow")
ap.add_argument("--sama-kamera", action="store_true", help="okno i film tylko z przedniej kamery")
ap.add_argument("--realny-czas", action="store_true", help="jedz w tempie 1:1 (jesli komputer nadaza) i nagraj film 1:1")
ap.add_argument("--trzymaj-strone", action="store_true", help="A*: po wybraniu strony omijania trzymaj ja do miniecia przeszkody")
ap.add_argument("--nazwa", default=None, help="nazwa nagrania i wpisu w wyniki.csv")
ap.add_argument("--programowo", action="store_true", help="renderowanie bez GPU (gdy obraz sie nie pojawia)")
args = ap.parse_args()
if args.na_zywo:
    # Qt konczy program bez ostrzezenia, gdy nie ma dostepu do ekranu, wiec sprawdzamy to wczesniej
    import subprocess as _sp
    if _sp.run([sys.executable, "-c", "import cv2, numpy; cv2.imshow('x', numpy.zeros((8, 8), numpy.uint8)); cv2.waitKey(1)"], capture_output=True).returncode:
        print("Brak dostepu do ekranu w kontenerze: jade bez okna podgladu, film i tak sie nagra.")
        args.na_zywo = False
if args.programowo:
    os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"
if args.nazwa is None:
    args.nazwa = "_".join(a.lstrip("-") for a in sys.argv[1:] if a not in ("--gui", "--programowo", "--bez-video")) or "okrazenie"
if args.stara_kamera:
    follow2.P.asphalt, follow2.P.use_mem = False, False
follow2.P.offset, follow2.P.v_max = 3.5, args.predkosc
CAM_H, CY, CX = 0.57, 200.0, 320.0
SIZE, STOP_CLASS = 416, 11


class Detector:
    # YOLOX-nano (COCO, klasa "stop sign")
    def __init__(self):
        self.net = cv2.dnn.readNetFromONNX(HERE + "/../../rover_perception/models/yolox_nano.onnx")
        grid, stride = [], []
        for st in (8, 16, 32):
            n = SIZE // st
            x, y = np.meshgrid(np.arange(n), np.arange(n))
            grid.append(np.stack((x, y), 2).reshape(-1, 2))
            stride.append(np.full((n * n, 1), st))
        self.grid, self.stride = np.concatenate(grid), np.concatenate(stride)

    def find(self, bgr):
        h, wd = bgr.shape[:2]
        r = min(SIZE / h, SIZE / wd)
        small = cv2.resize(bgr, (int(wd * r), int(h * r)))
        pad = np.full((SIZE, SIZE, 3), 114, np.uint8)
        pad[:small.shape[0], :small.shape[1]] = small
        self.net.setInput(pad.transpose(2, 0, 1)[None].astype(np.float32))
        out = self.net.forward()[0]
        score = out[:, 4] * out[:, 5 + STOP_CLASS]
        i = int(score.argmax())
        if score[i] < 0.45:
            return None
        cx, cy = (out[i, :2] + self.grid[i]) * self.stride[i] / r
        bw, bh = np.exp(out[i, 2:4]) * self.stride[i] / r
        return float(score[i]), (int(cx - bw / 2), int(cy - bh / 2), int(bw), int(bh))


def find_sign(det, hd):
    # najpierw zolta tablica (kolor), potem YOLOX na powiekszonym wycinku wokol niej
    hsv = cv2.cvtColor(hd[200:520], cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, (18, 150, 80), (35, 255, 255))
    n, _, st, cen = cv2.connectedComponentsWithStats(m)
    blobs = [k for k in range(1, n) if st[k, 4] > 60 and 0.6 < st[k, 2] / st[k, 3] < 1.6]
    for k in sorted(blobs, key=lambda k: -st[k, 4])[:2]:
        size = int(max(100, 6 * st[k, 2]))
        x0, y0 = int(max(0, cen[k][0] - size / 2)), int(max(0, cen[k][1] + 200 - size / 2))
        r = det.find(cv2.resize(hd[y0:y0 + size, x0:x0 + size], (416, 416), interpolation=cv2.INTER_CUBIC))
        if r:
            score, (bx, by, bw, bh) = r
            f = size / 416
            return score, (int(x0 + bx * f) // 2, int(y0 + by * f) // 2, int(bw * f) // 2, int(bh * f) // 2)
    return None


if os.environ.get("GZ2D"):
    from gz2d import Gz, find_sign    # szybki model 2D zamiast Gazebo


def orange_line(cam, obstacle):
    # pomaranczowa linia STOP (0,15 m, przez caly tor): odleglosc z rzutu na ziemie
    hsv = cv2.cvtColor(cam[206:], cv2.COLOR_BGR2HSV)
    m = (hsv[:, :, 0] >= 6) & (hsv[:, :, 0] <= 24) & (hsv[:, :, 1] > 120) & (hsv[:, :, 2] > 70) & ~obstacle[206:]
    n = m.sum(1)
    rows = np.flatnonzero(n > 110)
    if not len(rows):
        return None
    v = 206 + float(rows[np.argmax(n[rows])])
    return FX * CAM_H / (v - CY)


U, V = np.meshgrid(np.arange(640), np.arange(400))


def from_depth(dep, rng):
    Z = np.where(np.isfinite(dep), dep, 1e3)
    height = CAM_H - (V - CY) * Z / FX
    bearing = np.arctan((CX - U) / FX)
    obstacle = (height > 0.12) & (height < 1.3) & (Z < 10) & (np.abs(bearing) < DEPTH_HALF)
    mask = cv2.dilate(((height > 0.08) & (Z < 30)).astype(np.uint8) * 255, np.ones((3, 3), np.uint8))
    near = np.where(obstacle, Z, np.inf)[:, ::4].min(0)
    u = U[0, ::4]
    ok = np.isfinite(near)
    z = near[ok] * (1 + rng.normal(0, 0.002 + 0.0035 * near[ok]))
    return np.stack((z + CAMX, (CX - u[ok]) * z / FX), 1), mask, obstacle


def to_img(x, y):
    xc = x - CAMX
    return (int(CX - FX * y / xc), int(CY + FX * CAM_H / xc)) if xc > 0.9 else None


def polyline(img, pts, color, th):
    q = [to_img(*p) for p in pts]
    for a, b in zip(q, q[1:]):
        if a and b and abs(a[0]) < 3000 and abs(b[0]) < 3000:
            cv2.line(img, a, b, color, th, cv2.LINE_AA)


def text(img, s, x, y, color=(255, 255, 255), scale=0.55):
    cv2.putText(img, s, (x, y), 0, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, s, (x, y), 0, scale, color, 1, cv2.LINE_AA)


def body(nav, q):
    d = q - nav.e[:2]
    c, s = math.cos(nav.e[2]), math.sin(nav.e[2])
    return np.stack((d @ (c, s), d @ (-s, c)), -1)


OVER = cv2.imread(HERE + "/mapa.jpg")
TS = 0.25 * w.S
_route = ((w.P - w.mn) * TS).astype(np.int32)
cv2.polylines(OVER, [_route], True, (255, 160, 0), 2, cv2.LINE_AA)
for o in w.obst:
    cv2.circle(OVER, tuple(((o - w.mn) * TS).astype(int)), 6, (0, 140, 255), -1)
for i in w.STOPS:
    cv2.circle(OVER, tuple(_route[i]), 8, (0, 0, 255), 2)
_lo, _hi = _route.min(0) - 60, _route.max(0) + 60
OVER = OVER[max(0, _lo[1]):_hi[1], max(0, _lo[0]):_hi[0]]
_off = np.maximum(_lo, 0)


def hud(drv, cam, ext, rows_pts, depth_pts, obstacle, nav, path, stop_box, stop_d, sectors, pose, trail, status):
    a = cam.copy()
    red = a[obstacle]
    a[obstacle] = (0.5 * red + (0, 0, 120)).astype(np.uint8)
    lines = body(nav, np.stack((LEFT, RIGHT))[:, np.arange(nav.i - 2, nav.i + 25) % w.N])
    for side, col in zip(lines, ((0, 220, 0), (0, 220, 0))):
        polyline(a, side, col, 1)
    edges = [(s + (CAMX, 0.0), col) for s, col in ((drv.left, (0, 255, 255)), (drv.right, (255, 0, 255)))]
    for pts_, col in edges:
        for q in pts_:
            p = to_img(*q)
            if p:
                cv2.circle(a, p, 3, col, -1, cv2.LINE_AA)
    xs_ = np.arange(1.5, 13.0, 0.5)
    fit = np.stack((xs_ + CAMX, np.polyval(drv.coef, xs_)), 1)
    polyline(a, fit, (255, 255, 255), 1)
    route = body(nav, w.P[np.arange(nav.i + 1, nav.i + 26) % w.N])
    if status[2].startswith("jedzie sama kamera"):
        route = fit - (0.0, follow2.P.offset)
    polyline(a, path if path else route, (0, 255, 255) if path else (255, 160, 0), 3)
    if stop_box:
        score, (x, y, bw, bh) = stop_box
        cv2.rectangle(a, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
        text(a, "STOP %.2f %s" % (score, "%.1f m" % stop_d if stop_d else ""), max(0, x - 40), max(16, y - 6), (0, 255, 0))
    text(a, "lewa (zolty), prawa (roz), sledzona (bialy), cel jazdy (niebieski), prawda z mapy (zielen)", 6, 16, scale=0.4)
    b = ext.copy()
    text(b, "Gazebo: widok zza auta", 6, 16)
    c = np.full((400, 640, 3), 30, np.uint8)
    S, o = 19.0, np.array((320, 320))
    px = lambda p: (int(o[0] - p[1] * S), int(o[1] - p[0] * S))
    for k in range(8):
        ang, d = k * math.pi / 4, min(sectors[k], 12.0)
        arc = [px((d * math.cos(ang + t), d * math.sin(ang + t))) for t in np.linspace(-math.pi / 8 + 0.03, math.pi / 8 - 0.03, 8)]
        cv2.polylines(c, [np.int32(arc)], False, (200, 80, 200) if sectors[k] < 12 else (80, 60, 80), 2, cv2.LINE_AA)
    for side in lines:
        cv2.polylines(c, [np.int32([px(p) for p in side])], False, (0, 150, 0), 1, cv2.LINE_AA)
    for pts_, col in edges:
        for q in pts_:
            cv2.circle(c, px(q), 2, col, -1)
    cv2.polylines(c, [np.int32([px(p) for p in fit])], False, (255, 255, 255), 1, cv2.LINE_AA)
    for p in depth_pts:
        cv2.circle(c, px(p), 2, (60, 60, 255), -1)
    cv2.polylines(c, [np.int32([px(p) for p in route])], False, (255, 160, 0), 2, cv2.LINE_AA)
    if path:
        cv2.polylines(c, [np.int32([px(p) for p in path])], False, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.rectangle(c, px((0.55, 0.3)), px((-0.55, -0.3)), (255, 120, 40), -1)
    text(c, "z gory (uklad auta): linie, glebia OAK, 8 sektorow lidaru (fiolet)", 6, 16, scale=0.45)
    d = np.full((400, 640, 3), 30, np.uint8)
    m = OVER.copy()
    if len(trail) > 1:
        cv2.polylines(m, [((np.array(trail) - w.mn) * TS - _off).astype(np.int32)], False, (255, 255, 255), 3, cv2.LINE_AA)
    cv2.circle(m, tuple(((np.array(pose[:2]) - w.mn) * TS - _off).astype(int)), 10, (0, 255, 255), -1)
    f = min(640 / m.shape[1], 310 / m.shape[0])
    m = cv2.resize(m[::-1], None, fx=f, fy=f, interpolation=cv2.INTER_AREA)
    d[:m.shape[0], (640 - m.shape[1]) // 2:(640 - m.shape[1]) // 2 + m.shape[1]] = m
    for k, s in enumerate(status):
        text(d, s, 10, 335 + 22 * k)
    return np.vstack((np.hstack((a, b)), np.hstack((c, d))))


def nearest(x, y, i):
    ix = np.arange(i - 30, i + 60) % w.N
    j = ix[((w.P[ix] - (x, y)) ** 2).sum(1).argmin()]
    return int(j), float((np.array((x, y)) - w.P[j]) @ w.NL[j])


def main():
    rng = np.random.default_rng(args.seed)
    det = Detector()
    cfg = dict(przesuniecie=args.przesuniecie, skala=args.skala, dryf=args.dryf)
    first = dict(start=w.START, porsche=w.forks[0] - 80, petla=w.forks[1] - 80, zachodni=w.forks[2] - 80,
                 stop1=w.STOPS[0] - 60, stop2=w.STOPS[1] - 60)[args.miejsce] % w.N
    if args.start is not None:
        first = int(w.START + args.start) % w.N
    i = last = first
    x, y, h = w.P[i][0], w.P[i][1], math.atan2(w.T[i][1], w.T[i][0])
    nav = algo.MapNav(i, rng, cfg)
    drv = follow2.Driver()
    mem = np.empty((0, 2))
    side = 0
    mozg = gps_bias = None
    if args.tryb == "drzewo":
        import mozg as M
        mozg = M.Mozg(i, rng, cfg, args.predkosc, args.bez_mapy, args.pelzanie, args.pelzanie_v, args.wariant)
        gps_bias = rng.normal(0, 1.2, 2)
    g = Gz(args.gui, dict(wyjazdy="silesia_okrazenie", brak="silesia_skrajny", obie="silesia_obie")[args.swiat])
    if args.bloczki:
        ob = []
        for sp in args.bloczki.split(","):
            ds, bok = map(float, sp.split(":"))
            k = int(first + ds) % w.N
            p = w.P[k] + w.NL[k] * bok
            ob.append((p[0], p[1], math.atan2(w.T[k][1], w.T[k][0])))
        w.obst = np.array([o[:2] for o in ob])
        g.boxes = [(o[0], o[1], o[2], 0.4, 0.4, 0.6, (0, 100, 255)) for o in ob]
        g.pos = w.obst
    if args.gui:
        preview.follow_car()
    if not args.bez_video and not shutil.which("ffmpeg"):
        print("brak ffmpeg: jade bez nagrywania")
        args.bez_video = True
    video = None
    if not args.bez_video:
        video = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", "960x600" if args.sama_kamera else "1280x800", "-r", "5" if args.realny_czas else "15", "-i", "-",
                                  "-c:v", "libx264", "-preset", "veryfast", "-crf", "30", "-pix_fmt", "yuv420p", HERE + "/%s.mp4" % args.nazwa], stdin=subprocess.PIPE)
    web = preview.Preview(args.port) if args.port else None
    crossings = preview.Crossings(HERE + "/%s_bledy.mp4" % args.nazwa, not args.bez_video)
    v = rate = t = done = 0.0
    goal = args.metry or (w.N + 5 if args.miejsce == "start" else 200)
    fails, trail, stops, replans, min_margin = [], [], [], 0, 9.0
    wezly, stoi, stoi_max = {}, 0.0, 0.0
    stop_at, wait_until, last_stop = None, None, -100.0
    sign_at, sign_frames, by_sign, sign_total = -100.0, 0, False, 0
    zegar = start_zegar = None
    try:
        while done < goal and t < goal * 1.2 + 120:
            if args.realny_czas:
                if zegar is None:
                    zegar = start_zegar = time.time()
                else:
                    zegar += DT
                    time.sleep(max(0.0, zegar - time.time()))
                    zegar = max(zegar, time.time())
            cam, dep, ext, hd = g.step(x, y, h)
            if args.czarno and args.czarno[0] <= done < sum(args.czarno):
                cam, hd = np.zeros_like(cam), np.zeros_like(hd)
            if args.swiatlo != 1.0 or args.szum or args.rozmycie:
                f = cam.astype(np.float32) * args.swiatlo
                if args.szum:
                    f += rng.normal(0, args.szum, (400, 640, 1))
                cam = np.clip(f, 0, 255).astype(np.uint8)
                if args.rozmycie:
                    cam = cv2.GaussianBlur(cam, (0, 0), args.rozmycie)
            pts, Ctx.mask, obstacle = from_depth(dep, rng)
            if args.bez_glebi:
                pts, obstacle, Ctx.mask = np.empty((0, 2)), np.zeros_like(obstacle), np.zeros_like(Ctx.mask)
            if mozg:
                box = find_sign(det, hd)
                stop_d = None
                if box:
                    _, (bx, by, bw, bh) = box
                    part = dep[max(0, by + bh // 3):by + 2 * bh // 3 + 1, max(0, bx + bw // 3):bx + 2 * bw // 3 + 1]
                    part = part[np.isfinite(part)]
                    stop_d = float(np.median(part)) if part.size else None
                gps = np.array((x, y)) + gps_bias + rng.normal(0, 0.3, 2) if g.steps % 5 == 0 else None
                cv_, crate = mozg.step(t, done, DT, v, rate, cam, pts, box, orange_line(cam, obstacle), gps)
                nav, drv, path, wait_until, by_sign = mozg.nav, mozg.drv, mozg.path, mozg.wait_until, mozg.by_sign
                rows_pts = [(xx + CAMX, yy) for xx, ys in mozg.rows if xx <= 11 for yy in ys]
                replans += path is not None
                wezly[mozg.wezel] = wezly.get(mozg.wezel, 0) + 1
                if os.environ.get("DBG") and 1105 <= i <= 1135 and g.steps % 2 == 0:
                    print("DBG", i, round(float((np.array((x, y)) - w.P[i]) @ w.NL[i]), 2), mozg.wezel, "roz %.2f blad %.2f %.2f kurs %.1f odrz %d" % (mozg.rozjazd(), *(nav.e[:2] - (x, y)), math.degrees(math.atan2(math.sin(nav.e[2] - h), math.cos(nav.e[2] - h))), nav.odrzucone), np.round(drv.coef, 3), flush=True)
                if mozg.stop_done:
                    s_i = min(w.STOPS, key=lambda k: abs((k - i + w.N // 2) % w.N - w.N // 2))
                    front = np.array((x, y)) + 0.5 * np.array((math.cos(h), math.sin(h)))
                    stops.append(dict(przed_linia_m=round(float((w.P[s_i] - front) @ w.T[s_i]), 2), **mozg.stop_done))
                    print("STOP zaliczony", stops[-1], flush=True)
            else:
                mem = np.concatenate((algo.move(mem, v, -rate, DT), pts)) if len(mem) else pts
                mem = mem[(mem[:, 0] > -1) & (mem[:, 0] < 12)]
                if len(mem) > 200:
                    mem = mem[np.unique(np.round(mem / 0.25).astype(int), axis=0, return_index=True)[1]]
                Ctx.pts = mem
                nav.predict(v, rate, DT)
                rows = algo.follow2.candidates(cam, follow2.P)
                nav.update(rows)
                rows_pts = [(xx + CAMX, yy) for xx, ys in rows if xx <= 11 for yy in ys]
                if args.tryb == "mapa":
                    tx, ty = nav.path(5)
                    cv_, crate = algo.pursue(tx, ty, args.predkosc)
                    route = np.array([nav.path(k) for k in range(1, 11)])
                    goal_pt = nav.path(11)
                else:
                    drv.frame(t, cam)
                    cv_, crate = drv.cmd
                    a_, b_, c_ = drv.coef
                    xs = np.arange(1.0, 11.0)
                    cy = a_ * xs * xs + b_ * xs + c_
                    route = np.stack((xs, cy - 4.0), 1)
                    goal_pt = (10.0, float(cy[-1] - 4.0))
                path = None
                seen = mem[mem[:, 0] > -0.5] if args.trzymaj_strone else pts
                ahead = seen[(seen[:, 0] > 0) & (seen[:, 0] < 9)]
                wall = getattr(drv, "barrier", None)          # barriers are track edges, not things to drive around
                if wall is not None and len(wall) and len(ahead):
                    ahead = ahead[np.hypot(*(ahead[:, None] - wall[None]).transpose(2, 0, 1)).min(1) > 0.5]
                if not args.bez_astar and len(ahead) and np.hypot(*(ahead[:, None] - route[None]).transpose(2, 0, 1)).min() < 1.8:
                    if args.tryb == "mapa":
                        lines = body(nav, np.vstack((LEFT[np.arange(nav.i - 2, nav.i + 15) % w.N], RIGHT[np.arange(nav.i - 2, nav.i + 15) % w.N])))
                    else:
                        lines = np.concatenate((np.stack((xs, cy), 1), np.stack((xs, cy - drv.lane.width), 1)))
                        lines = np.concatenate((lines, lines + (0.5, 0)))
                    target = (min(goal_pt[0], 11.0), goal_pt[1])
                    blocking = ahead[np.hypot(*(ahead[:, None] - route[None]).transpose(2, 0, 1)).min(1) < 1.8]
                    path = None
                    if side:
                        far = blocking[blocking[:, 0] > 1.0]
                        fence = [far - (0.0, side * k) for k in np.arange(0.3, 3.1, 0.3)]
                        path = algo.astar(np.concatenate([seen] + fence), lines, target)
                    if not path:
                        path = algo.astar(seen, lines, target)
                        if path and args.trzymaj_strone:
                            box_x, box_y = np.median(blocking, 0)
                            px_, py_ = min(path, key=lambda q: abs(q[0] - box_x))
                            side = 1 if py_ > box_y else -1
                    if path:
                        replans += 1
                        qx, qy = next((q for q in path if math.hypot(*q) > 3.0), path[-1])
                        cv_, crate = algo.pursue(qx, qy, 1.5)
                    else:
                        cv_, crate = 0.0, 0.0
                else:
                    side = 0
                box = find_sign(det, hd)
                stop_d = None
                if box:
                    _, (bx, by, bw, bh) = box
                    part = dep[max(0, by + bh // 3):by + 2 * bh // 3 + 1, max(0, bx + bw // 3):bx + 2 * bw // 3 + 1]
                    part = part[np.isfinite(part)]
                    stop_d = float(np.median(part)) if part.size else None
                    sign_at = done
                    sign_frames += 1
                line_d = orange_line(cam, obstacle)
                s_i = min(w.STOPS, key=lambda k: (k - i) % w.N)
                to_map = (s_i - nav.i) % w.N if args.tryb == "mapa" else 999
                if line_d is not None and line_d < 9 and done - last_stop > 30 and wait_until is None and (done - sign_at < 25 or to_map < 25):
                    stop_at = done + line_d + CAMX - 0.5 - 0.6
                    by_sign = done - sign_at < 25
                if stop_at is not None and wait_until is None:
                    left = stop_at - done
                    cv_ = min(cv_, math.sqrt(max(0.0, 2 * 0.6 * left)))
                    if left < 0.15 or (left < 0.6 and v < 0.25):
                        wait_until, cv_ = t + 3.0, 0.0
                if wait_until is not None:
                    cv_, crate = 0.0, 0.0
                    if t >= wait_until and v < 0.05:
                        s_i = min(w.STOPS, key=lambda k: abs((k - i + w.N // 2) % w.N - w.N // 2))
                        front = np.array((x, y)) + 0.5 * np.array((math.cos(h), math.sin(h)))
                        stops.append(dict(przed_linia_m=round(float((w.P[s_i] - front) @ w.T[s_i]), 2), znak_wykryty=by_sign, klatki_ze_znakiem=sign_frames, t=round(t, 1)))
                        print("STOP zaliczony", stops[-1], flush=True)
                        wait_until, stop_at, sign_frames, last_stop = None, None, 0, done
            v += max(-1.5 * DT, min(0.8 * DT, cv_ - v))
            rate += (-crate - rate) * min(1.0, DT / 0.25)
            h += rate * DT
            x += v * math.cos(h) * DT
            y += v * math.sin(h) * DT
            t += DT
            i, off = nearest(x, y, i)
            done += (i - last + w.N // 2) % w.N - w.N // 2
            last = i
            margin = w.HALF - abs(off) - 0.4
            min_margin = min(min_margin, margin)
            hit = any(math.hypot(x - q[0], y - q[1]) < 0.75 for q in w.obst)
            crossed = None
            if margin < 0 or hit:
                crossed = "PRZEKROCZENIE LINII" if not hit else "UDERZONA PRZESZKODA"
                crossed += "  nr %d, %.0f m" % (len(fails) + 1, done)
                fails.append((int(i), "przeszkoda" if hit else "linia"))
                print("BLAD", fails[-1], flush=True)
                j = (i + 14) % w.N
                done += 14
                last = i = j
                x, y, h = w.P[j][0], w.P[j][1], math.atan2(w.T[j][1], w.T[j][0])
                nav = algo.MapNav(j, rng, cfg)
                drv = follow2.Driver()
                if mozg:
                    mozg = M.Mozg(j, rng, cfg, args.predkosc, args.bez_mapy, args.pelzanie, args.pelzanie_v, args.wariant)
                    nav, drv = mozg.nav, mozg.drv
                mem = np.empty((0, 2))
                side = 0
                v = rate = 0.0
            stoi = stoi + DT if v < 0.05 else 0.0
            stoi_max = max(stoi_max, stoi)
            if os.environ.get("DBG"):
                print("V %.1f %.3f %.3f" % (t, v, done), flush=True)
            trail.append((x, y))
            if video or web:
                status = ["czas %4.0f s   droga %4.0f / %d m   %.1f m/s" % (t, done, w.N, v),
                          "bledy: %d   STOP: %d z %d   blad pozycji %.2f m" % (len(fails), len(stops), len(w.STOPS), math.hypot(nav.e[0] - x, nav.e[1] - y)),
                          "drzewo: %s" % mozg.wezel if mozg else "STOI na STOP (linia pomaranczowa%s)" % (" + znak" if by_sign else "") if wait_until is not None else "omija przeszkode (A*)" if path else "jedzie po mapie dopasowanej liniami" if args.tryb == "mapa" else "jedzie sama kamera (mapa tylko do podgladu)"]
                frame = hud(drv, cam, ext, rows_pts, pts, obstacle, nav, path, box, stop_d, g.sectors, (x, y), trail, status)
                if args.sama_kamera:
                    frame = cv2.resize(frame[:400, :640], (960, 600))
                    lin = min(((w.P[k] - (x, y)) @ w.T[k] - 0.5, k) for k in w.STOPS if np.hypot(*(w.P[k] - (x, y))) < 40) if any(np.hypot(*(w.P[k] - (x, y))) < 40 for k in w.STOPS) else None
                    text(frame, "predkosc %.2f m/s   prowadzi: %s%s" % (v, mozg.wezel if mozg else args.tryb, "" if lin is None or lin[0] < 0 else "   do linii STOP %.1f m" % lin[0]), 12, 580, scale=0.8)
                if video:
                    video.stdin.write(frame.tobytes())
                if web:
                    web.update(frame)
                if not args.sama_kamera:
                    crossings.add(frame, crossed)
                if args.na_zywo:
                    try:
                        cv2.imshow("podglad kamer", frame)
                        cv2.waitKey(1)
                    except cv2.error as e:
                        print("Nie da sie otworzyc okna podgladu:", str(e).strip().splitlines()[-1])
                        args.na_zywo = False
            if g.steps % 250 == 0:
                print("droga %.0f m, bledy %d, stopy %d" % (done, len(fails), len(stops)), flush=True)
    finally:
        g.close()
        crossings.close()
        if start_zegar:
            print("tempo jazdy: %.2f x czasu rzeczywistego" % (t / max(time.time() - start_zegar, 1e-3)), flush=True)
        if video:
            video.stdin.close()
            video.wait()
        csv = HERE + "/wyniki.csv"
        new = not os.path.exists(csv)
        with open(csv, "a") as f:
            if new:
                f.write("nazwa,droga_m,czas_s,bledy_linia,trafione_przeszkody,stopy,odleglosci_przed_linia_m,min_zapas_m\n")
            f.write("%s,%.0f,%.0f,%d,%d,%d,%s,%.2f\n" % (args.nazwa, done, t, sum(e[1] == "linia" for e in fails),
                    sum(e[1] != "linia" for e in fails), len(stops), " ".join(str(s["przed_linia_m"]) for s in stops), min_margin))
        print("WYNIK: droga %.0f m, czas %.0f s, bledy %s, STOP %s, klatki z A* %d, min. zapas do linii %.2f m, najdluzszy postoj %.0f s, galezie %s" % (done, t, fails, stops, replans, min_margin, stoi_max, wezly), flush=True)


main()
