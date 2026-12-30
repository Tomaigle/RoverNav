# jazda sama kamera: sledzenie LEWEJ linii z ciagloscia (ruch wlasny z predkosci i obrotu, bez GPS)
# na tym torze i kierunku wszystkie odnogi odchodza w prawo, wiec lewa krawedz jest ciagla
import math
import numpy as np
import cv2

HFOV, CAM_H = 1.66, 0.57
X_MIN, X_MAX = 1.5, 15.0
KERNEL = cv2.getStructuringElement(cv2.MORPH_RECT, (41, 1))


class P:
    side = 1            # 1 = trzymaj sie lewej linii, -1 = prawej
    v_max = 2.0
    v_min = 0.8
    a_lat = 1.5         # m/s2: ograniczenie predkosci w zakretach
    r_min = 1.6
    width = 10.6        # m: szerokosc miedzy liniami (start), dalej mierzona
    offset = 3.0        # m: odleglosc od sledzonej linii; None = polowa szerokosci
    look = 7.0
    gate0 = 0.7         # m: bramka wokol przewidywanej linii
    gate_k = 0.08       # przyrost bramki na metr odleglosci
    slope_gate = 0.45   # m bocznie na m w przod ponad przewidywany kierunek
    memory = 25         # m wstecz i w przod pamietanych punktow
    skok_m = 0.6        # m: wiekszy przeskok sledzonej linii w jednej klatce odrzucamy
    skok_n = 10         # najwyzej tyle klatek z rzedu
    a_max = 0.05        # y = a x^2 + ...: promien co najmniej 10 m (tor: najciasniej ok. 15 m)
    lost_s = 2.5        # s na samej pamieci, potem stoj
    other = True        # gdy sledzona linia znika, uzyj drugiej
    th = 28             # prog top-hat
    outer = True
    slope_max = 1.5
    gate_in = 0.35
    branch = 0.35
    hist = 4
    use_mem = True
    mem = None
    asphalt = True
    min_len = 0.0
    guard = 0.0
    guard_len = 6.0
    join_lost = 3.0
    offset_curve = None
    curve_a = 0.012
    bev = False
    local = False
    seg = 1.2
    step = 0.5
    support = 0.7
    join = 1.3
    reach = 3.5
    w_out = 1.5
    w_len = 0.15
    gap = 4.0


def candidates(bgr, p):
    h, w = bgr.shape[:2]
    fx = (w / 2) / math.tan(HFOV / 2)
    hsv = cv2.cvtColor(bgr[h // 2:], cv2.COLOR_BGR2HSV)
    val = hsv[:, :, 2]
    top = cv2.morphologyEx(val, cv2.MORPH_TOPHAT, KERNEL)
    white = (top > p.th) & (hsv[:, :, 1] < 60) & (val > 90)
    out = []
    for v in range(h - 1, h // 2 + 5, -2):
        x = fx * CAM_H / (v - h / 2)
        if not X_MIN <= x <= X_MAX:
            continue
        row = np.concatenate(([0], white[v - h // 2].view(np.int8), [0]))
        e = np.flatnonzero(np.diff(row))
        sat = hsv[v - h // 2, :, 1]
        d = int(0.3 * fx / x) + 2
        ys = [(w / 2 - (a + b) / 2) * x / fx for a, b in zip(e[::2], e[1::2])
              if (b - a) * x / fx < 1.0 and (not p.asphalt or min(sat[max(0, a - d)], sat[min(w - 1, b + d)]) < 45)]
        out.append((x, ys))
    return out


def paths(rows, coef, p):
    # wszystkie ciagle linie z obrazu; odnoga dziedziczy poczatek linii, od ktorej sie oddziela
    segs, done = [], []
    for x, ys in rows:
        used = set()
        for q in ys:
            best = None
            for k, sg in enumerate(segs):
                lx, ly = sg[-1]
                if lx >= x or x - lx > p.gap:
                    continue
                if len(sg) > 1:
                    j = max(0, len(sg) - 1 - p.hist)
                    sl = (ly - sg[j][1]) / (lx - sg[j][0])
                else:
                    sl = float(np.polyval(np.polyder(coef), x))
                sl = max(-p.slope_max, min(p.slope_max, sl))
                err = abs(q - ly - sl * (x - lx))
                if err < p.gate_in + p.branch * (x - lx) and (best is None or err < best[0]):
                    best = (err, k)
            if best is None:
                segs.append([(x, q)])
            elif best[1] in used:
                segs.append(segs[best[1]][:-1] + [(x, q)])        # rozwidlenie
            else:
                used.add(best[1])
                segs[best[1]].append((x, q))
    return [np.array(sg) for sg in segs if len(sg) >= 4 and sg[-1][0] - sg[0][0] >= p.min_len]


def trace(rows, coef, p, side, found=None):
    best = None
    if not hasattr(p, "join_now"):
        p.join_now = p.join
    m = getattr(p, "mem", None)

    def base(x):
        y = np.polyval(coef, x)
        if m is not None and len(m) >= 6 and p.outer:
            o = np.argsort(m[:, 0])
            inside = (x >= m[o[0], 0]) & (x <= m[o[-1], 0])
            y = np.where(inside, np.interp(x, m[o, 0], m[o, 1]), y)
        return y

    for a in (paths(rows, coef, p) if found is None else found):
        d = side * (a[:, 1] - base(a[:, 0]))
        if np.abs(d).min() > p.join_now:
            continue
        if d.max() > p.reach or d.min() < -p.join - 1.0 and p.outer:
            a = a[(d < p.reach) & (d > -p.join - 1.0)]
            if len(a) < 4:
                continue
            d = side * (a[:, 1] - base(a[:, 0]))
        far = d[len(d) // 2:].mean()
        score = (p.w_out * far if p.outer else -p.w_out * np.abs(d).mean()) + p.w_len * np.ptp(a[:, 0]) - np.abs(d[:3]).mean()
        if best is None or score > best[0]:
            best = (score, a)
    return best[1] if best else np.empty((0, 2))


RES, XF, YW = 0.08, 15.0, 10.0
_maps = {}
ANG = np.radians(np.arange(48, -49, -6))


def bev(bgr, p):
    # maska bieli rzutowana na ziemie (piksel = 8 cm)
    h, w = bgr.shape[:2]
    fx = (w / 2) / math.tan(HFOV / 2)
    if (w, h) not in _maps:
        X, Y = np.meshgrid(np.arange(1.5, XF, RES), np.arange(-YW, YW, RES), indexing="ij")
        _maps[w, h] = ((w / 2 - fx * Y / X).astype(np.float32), (fx * CAM_H / X).astype(np.float32))
    hsv = cv2.cvtColor(bgr[h // 2:], cv2.COLOR_BGR2HSV)
    val = hsv[:, :, 2]
    top = cv2.morphologyEx(val, cv2.MORPH_TOPHAT, KERNEL)
    white = ((top > p.th) & (hsv[:, :, 1] < 60) & (val > 90)).astype(np.uint8) * 255
    m = cv2.remap(white, _maps[w, h][0], _maps[w, h][1], cv2.INTER_LINEAR)
    return cv2.dilate((m > 90).astype(np.uint8), np.ones((3, 3), np.uint8))


def walk(m, coef, p, side):
    # idz wzdluz linii krokami; przy rozwidleniu bierz kierunek najbardziej po zewnetrznej
    H, W = m.shape

    def hit(x, y):
        i = ((x - 1.5) / RES).astype(int)
        j = ((y + YW) / RES).astype(int)
        ok = (i >= 0) & (i < H) & (j >= 0) & (j < W)
        out = np.zeros(x.shape, bool)
        out[ok] = m[i[ok], j[ok]] > 0
        return out

    start = None
    for x in np.arange(2.0, 13.0, 0.4):
        pred = float(np.polyval(coef, x))
        ys = pred + np.arange(-1.2, 1.21, RES)
        on = hit(np.full(len(ys), x), ys)
        if on.any():
            c = ys[on]
            y = c[np.argmin(np.abs(c - pred))]
            start = (x, float(y))
            break
    if start is None:
        return np.empty((0, 2))
    x, y = start
    head = math.atan(float(np.polyval(np.polyder(coef), x)))
    r = np.linspace(0.2, p.seg, 9)
    pts, miss = [(x, y)], 0
    for _ in range(40):
        a = head + side * ANG                     # od skrajnie zewnetrznego do wewnetrznego
        score = hit(x + np.cos(a)[:, None] * r, y + np.sin(a)[:, None] * r).mean(1)
        good = np.flatnonzero(score >= p.support)
        if len(good):
            end = good[0]
            while end + 1 in good:
                end += 1
            group = np.arange(good[0], end + 1)
            k = group[np.argmax(score[group] - 0.001 * np.abs(group - group.mean()))] if p.outer else good[np.argmin(np.abs(ANG[good]))]
            head = float(a[k])
            miss = 0
        else:
            miss += 1
            if miss > 4:
                break
        x += p.step * math.cos(head)
        y += p.step * math.sin(head)
        if not (1.5 <= x < XF and abs(y) < YW) or abs(head) > 2.0:
            break
        if not miss:
            pts.append((x, y))
    return np.array(pts) if len(pts) > 3 else np.empty((0, 2))


class Inner:
    def __init__(self, p):
        self.__dict__.update({k: getattr(p, k) for k in dir(p) if not k.startswith("_")})
        self.outer = False


class Lane:
    last = None
    width = 10.6


def behind(x, y, obst):
    # czy punkt lezy za przeszkoda (albo przy niej) patrzac z auta
    if not len(obst):
        return False
    r, a = math.hypot(x, y), math.atan2(y, x)
    ro = np.hypot(obst[:, 0], obst[:, 1])
    ao = np.arctan2(obst[:, 1], obst[:, 0])
    return bool(np.any((np.abs(ao - a) < 0.08) & (ro < r - 0.3)) or np.hypot(obst[:, 0] - x, obst[:, 1] - y).min() < 0.8)


class Driver:
    def __init__(self, p=P):
        self.p = p
        self.lane = Lane()
        self.lane.width = p.width
        self.cmd = (0.0, 0.0)
        self.mem = np.empty((0, 2))       # punkty sledzonej linii w ukladzie auta
        self.coef = np.array([0.0, 0.0, p.side * p.width / 2])
        self.t = None
        self.skoki = 0
        self.obst = np.empty((0, 2))      # przeszkody (glebia / lidar) w ukladzie auta

    def move(self, dt):
        v, rate = self.cmd
        dth = -rate * dt                  # NED: dodatni = w prawo
        if len(self.mem):
            q = self.mem - (v * dt, 0.0)
            c, s = math.cos(dth), math.sin(dth)
            self.mem = np.stack((q[:, 0] * c + q[:, 1] * s, -q[:, 0] * s + q[:, 1] * c), 1)
            self.mem = self.mem[(self.mem[:, 0] > -4) & (self.mem[:, 0] < self.p.memory)]

    def fit(self):
        m = self.mem[self.mem[:, 0] < 16]
        if len(m) < 6 or np.ptp(m[:, 0]) < 1.0:
            return False
        deg = 2 if np.ptp(m[:, 0]) > 5 else 1
        w = 1.0 / (1.0 + np.abs(m[:, 0]) / 8)
        k = np.polyfit(m[:, 0], m[:, 1], deg, w=w)
        keep = np.abs(np.polyval(k, m[:, 0]) - m[:, 1]) < 0.7
        if keep.sum() >= 6 and np.ptp(m[keep, 0]) >= 1.0:
            k = np.polyfit(m[keep, 0], m[keep, 1], deg, w=w[keep])
        coef = np.concatenate((np.zeros(3 - len(k)), k))
        if abs(coef[0]) > self.p.a_max:       # ciasniejszego luku na torze nie ma: ogranicz i dopasuj reszte
            coef[0] = math.copysign(self.p.a_max, coef[0])
            coef[1:] = np.polyfit(m[:, 0], m[:, 1] - coef[0] * m[:, 0] ** 2, 1, w=w)
        self.coef = coef
        return True

    def frame(self, t, bgr):
        p = self.p
        dt = 0.0 if self.t is None else t - self.t
        self.t = t
        self.move(dt)
        self.fit()
        rows = candidates(bgr, p)
        if len(self.obst):
            rows = [(x, [y for y in ys if not behind(x, y, self.obst)]) for x, ys in rows]
            self.mem = np.array([q for q in self.mem if not behind(q[0], q[1], self.obst)]).reshape(-1, 2)
        p.join_now = p.join_lost if self.lane.last is None or t - self.lane.last > 1.0 else p.join
        skok = False
        if p.bev:
            mask = bev(bgr, p)
            seen = walk(mask, self.coef, p, p.side)
        else:
            p.mem = self.mem if p.use_mem else None
            seen = trace(rows, self.coef, p, p.side)
        # skok w bok (np. na zewnetrzny brzeg kraweznika): pomin taka klatke, najwyzej skok_n razy z rzedu
        if len(seen) >= 5 and self.lane.last is not None and t - self.lane.last < 1.0 and self.skoki < p.skok_n:
            bliskie = seen[seen[:, 0] < seen[:, 0].min() + 4.0]
            if abs(np.median(bliskie[:, 1] - np.polyval(self.coef, bliskie[:, 0]))) > p.skok_m:
                self.skoki += 1
                self.lane.last = t
                seen = np.empty((0, 2))
                skok = True
        if len(seen) >= 5:
            self.skoki = 0
            self.lane.last = t
            near = self.mem
            if len(near):                 # nowy obraz zastepuje stara pamiec w tym samym zasiegu
                near = near[near[:, 0] < seen[:, 0].min()]
            self.mem = np.concatenate((near, seen))
            self.fit()
            other = self.coef - (0, 0, p.side * self.lane.width)
            o = trace(rows, other, Inner(p), -p.side)
            if len(o) >= 8:
                wd = float(np.median(p.side * (np.polyval(self.coef, o[:, 0]) - o[:, 1])))
                if abs(wd - self.lane.width) < 1.0:
                    self.lane.width = 0.97 * self.lane.width + 0.03 * wd
        elif p.other and not skok:
            other = self.coef - (0, 0, p.side * self.lane.width)
            o = trace(rows, other, Inner(p), -p.side)
            if len(o) >= 8:
                self.lane.last = t
                fake = o + (0.0, p.side * self.lane.width)
                self.mem = np.concatenate((self.mem[self.mem[:, 0] < fake[:, 0].min()], fake))
                self.fit()
        if self.lane.last is None or t - self.lane.last > p.lost_s:
            self.cmd = (0.0, 0.0)
            return
        a, b, c = self.coef
        off = p.offset if p.offset is not None else self.lane.width / 2

        if p.offset_curve is not None and p.side * a > p.curve_a:
            off = p.offset_curve

        def target(x):
            y = a * x * x + b * x + c
            s = 2 * a * x + b
            return y - p.side * off * math.sqrt(1 + min(s * s, 1.0))

        look = p.look if abs(a) < 0.02 else max(4.0, p.look - 2.5)
        y = target(look)
        if p.local and len(self.mem) > 5:
            m = self.mem[(self.mem[:, 0] > 0)]
            d = np.hypot(m[:, 0], m[:, 1] - p.side * off)
            r = np.hypot(m[:, 0], m[:, 1])
            near = m[np.abs(r - math.hypot(look, off)) < 1.2]
            if len(near) >= 3 and np.ptp(near, axis=0).max() > 0.5:
                c0 = near.mean(0)
                u = np.linalg.svd(near - c0)[2][0]
                if u[0] < 0:
                    u = -u
                nrm = np.array((u[1], -u[0])) * p.side        # w strone srodka toru
                g = c0 + nrm * off
                if g[0] > 1.0:
                    look = float(np.hypot(*g))
                    y = float(g[1])
        k = max(-1 / p.r_min, min(1 / p.r_min, 2 * y / (look ** 2 + y ** 2)))
        if p.guard:
            m = self.mem[(self.mem[:, 0] > 0.3) & (self.mem[:, 0] < p.guard_len + 3)]
            if len(m):
                ks = np.linspace(-1 / p.r_min, 1 / p.r_min, 41)          # dodatnie = w lewo
                s_ = np.linspace(0.3, p.guard_len, 16)
                kk = np.where(np.abs(ks) < 1e-6, 1e-6, ks)[:, None]
                ax, ay = np.sin(kk * s_) / kk, (1 - np.cos(kk * s_)) / kk
                clear = np.hypot(ax[:, :, None] - m[:, 0], ay[:, :, None] - m[:, 1]).min((1, 2))
                ok = np.flatnonzero(clear >= p.guard)
                k = float(ks[ok[np.argmin(np.abs(ks[ok] - k))]]) if len(ok) else float(ks[np.argmax(clear)])
        v = max(p.v_min, min(p.v_max, math.sqrt(p.a_lat / max(abs(k), abs(2 * a), 1e-3))))
        self.cmd = (v, -v * k)
