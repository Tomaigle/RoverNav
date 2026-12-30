# logika jazdy (ta sama co w symulatorze 2D): filtr linii z kamery, mapa dopasowywana liniami, A*
import heapq, math, os
import numpy as np, cv2
import follow2

CAMX = 0.52
HFOV, DEPTH_HALF = math.radians(127), math.radians(53)
follow2.HFOV = HFOV
FX = 320 / math.tan(HFOV / 2)


class _Tor:
    def __init__(self):
        d = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "tor.npz"))
        self.P, self.T, self.NL, self.CURV = d["P"], d["T"], d["NL"], d["CURV"]
        self.HALF, self.START, self.STOPS = float(d["HALF"]), int(d["START"]), [int(v) for v in d["STOPS"]]
        self.mn, self.S, self.obst, self.forks = d["mn"], float(d["S"]), d["obst"], [int(v) for v in d["forks"]]
        self.N, self.CW = len(self.P), 640


w = _Tor()
LEFT, RIGHT = w.P + w.NL * w.HALF, w.P - w.NL * w.HALF


class Ctx:
    mask = None
    pts = np.empty((0, 2))
    use_walls = True


_cand = follow2.candidates


def candidates(bgr, p):
    if not Ctx.use_walls:
        return _cand(bgr, p)
    img = bgr.copy()
    half = int(FX * math.tan(DEPTH_HALF))
    lo, hi = w.CW // 2 - half, w.CW // 2 + half
    img[:, lo:hi][Ctx.mask[:, lo:hi] > 0] = 60
    rows = _cand(img, p)
    q = Ctx.pts
    if not len(q):
        return rows
    ang, rr = np.arctan2(q[:, 1], q[:, 0]), np.hypot(q[:, 0], q[:, 1])
    order = np.argsort(ang)
    ang, rr = ang[order], rr[order]
    out = []
    for x, ys in rows:
        keep = []
        for y in ys:
            a = math.atan2(y, x)
            i, j = np.searchsorted(ang, (a - 0.03, a + 0.03))
            if not (j > i and math.hypot(x, y) > rr[i:j].min() + 0.6):
                keep.append(y)
        m = np.sort(q[np.abs(q[:, 0] - x) < 0.25, 1])
        for grp in np.split(m, np.flatnonzero(np.diff(m) > 0.8) + 1) if len(m) else []:
            y = float(grp.mean())
            if not keep or min(abs(y - k) for k in keep) > 0.9:
                keep.append(y)
        out.append((x, keep))
    return out


follow2.candidates = candidates


def move(pts, v, rate, dt):
    if not len(pts):
        return pts
    d = -rate * dt
    q = pts - (v * dt, 0.0)
    c, s = math.cos(d), math.sin(d)
    return np.stack((q[:, 0] * c + q[:, 1] * s, -q[:, 0] * s + q[:, 1] * c), 1)


def pursue(tx, ty, v_max, r_min=1.6):
    k = max(-1 / r_min, min(1 / r_min, 2 * ty / max(tx * tx + ty * ty, 0.1)))
    v = max(0.8, min(v_max, math.sqrt(1.5 / max(abs(k), 1e-3))))
    return v, -v * k


class MapNav:
    # pozycja w ukladzie mapy: start na linii startu, potem odometria wizualna + korekta liniami z kamery
    def __init__(self, i, rng, cfg):
        self.e = np.array((w.P[i][0], w.P[i][1], math.atan2(w.T[i][1], w.T[i][0])))
        self.e[:2] += w.T[i] * rng.normal(0, 0.5)
        off = cfg.get("przesuniecie", 0.0)
        self.e[:2] += w.NL[i] * off * rng.choice((-1, 1))
        self.e_full = np.array((self.e[0], self.e[1], self.e[2], 1.0, 0.0))
        self.P = np.diag((0.7 ** 2 + off ** 2, 0.7 ** 2 + off ** 2, math.radians(4) ** 2, 0.02 ** 2, math.radians(0.1) ** 2))
        self.i = i
        self.scale = 1 + rng.choice((-1, 1)) * cfg.get("skala", 0.02)
        self.bias = math.radians(cfg.get("dryf", 0.1)) * rng.choice((-1, 1))
        self.correct = cfg.get("korekta", True)
        self.rng = rng

    def predict(self, v, rate, dt):
        x, y, th, sc, bg = self.e_full
        om = rate + self.bias - bg
        d = v * self.scale * dt * sc + self.rng.normal(0, 0.01) * (v > 0)
        th += om * dt
        c, sn = math.cos(th), math.sin(th)
        F = np.eye(5)
        F[0, 2], F[1, 2] = -d * sn, d * c
        F[0, 3], F[1, 3] = v * self.scale * dt * c, v * self.scale * dt * sn
        F[2, 4] = -dt
        q = np.diag(((0.03 ** 2) * dt, (0.03 ** 2) * dt, (math.radians(0.3) ** 2) * dt, 1e-7 * dt, 1e-10 * dt))
        self.P = F @ self.P @ F.T + q
        self.e_full = np.array((x + d * c, y + d * sn, th, sc, bg))
        self.e = self.e_full[:3]
        ix = np.arange(self.i - 20, self.i + 40) % w.N
        self.i = int(ix[((w.P[ix] - self.e[:2]) ** 2).sum(1).argmin()])

    def update(self, rows):
        if not self.correct:
            return
        pts = np.array([(x + CAMX, y) for x, ys in rows if x <= 11 for y in ys])
        if len(pts) < 8:
            return
        ix = np.arange(self.i - 14, self.i + 30) % w.N
        ref = np.vstack((LEFT[ix], RIGHT[ix]))
        nrm = np.vstack((w.NL[ix], w.NL[ix]))
        x0, P0 = self.e_full.copy(), self.P
        Pi = np.linalg.inv(P0)
        x = x0.copy()
        for gate in (2.5, 1.6, 1.0, 0.8):
            c, s = math.cos(x[2]), math.sin(x[2])
            rel = pts @ np.array(((c, s), (-s, c)))
            world = rel + x[:2]
            d = ((world[:, None] - ref[None]) ** 2).sum(2)
            k = d.argmin(1)
            res = ((world - ref[k]) * nrm[k]).sum(1)
            ok = (np.abs(res) < gate) & (d[np.arange(len(k)), k] < gate * gate + 0.6)
            if ok.sum() < 8:
                return
            r, n, rel = res[ok], nrm[k][ok], rel[ok]
            H = np.zeros((len(r), 5))
            H[:, 0], H[:, 1], H[:, 2] = n[:, 0], n[:, 1], n[:, 1] * rel[:, 0] - n[:, 0] * rel[:, 1]
            sig2 = (0.25 + 0.02 * np.hypot(*(pts[ok].T))) ** 2 * max(1.0, len(r) / 12) * np.maximum(1.0, np.abs(r) / 0.4)
            A = H.T @ (H / sig2[:, None]) + Pi
            x = x + np.linalg.solve(A, -H.T @ (r / sig2) - Pi @ (x - x0))
        self.P = np.linalg.inv(A)
        self.e_full = x
        self.e = self.e_full[:3]

    def path(self, ahead):
        # punkt trasy z mapy w ukladzie auta
        q = w.P[(self.i + ahead) % w.N] - self.e[:2]
        c, s = math.cos(self.e[2]), math.sin(self.e[2])
        return float(q[0] * c + q[1] * s), float(-q[0] * s + q[1] * c)


RES, NX, NY = 0.3, 46, 48
GX_, GY_ = np.meshgrid(np.arange(NX) * RES - 0.6, (np.arange(NY) - NY // 2) * RES, indexing="ij")
NB = [(a, b, math.hypot(a, b)) for a in (-1, 0, 1) for b in (-1, 0, 1) if a or b]


def astar(obst, walls_pts, goal):
    img = np.full((NX, NY), 255, np.uint8)
    for pts in (obst, walls_pts):
        if len(pts):
            i = np.round((pts[:, 0] + 0.6) / RES).astype(int)
            j = np.round(pts[:, 1] / RES).astype(int) + NY // 2
            ok = (i >= 0) & (i < NX) & (j >= 0) & (j < NY)
            img[i[ok], j[ok]] = 0
    dist = cv2.distanceTransform(img, cv2.DIST_L2, 3) * RES
    cell = lambda x, y: (min(NX - 1, max(0, int(round((x + 0.6) / RES)))), min(NY - 1, max(0, int(round(y / RES)) + NY // 2)))
    start, end = cell(0, 0), cell(*goal)
    for margin in (1.1, 0.8, 0.55):
        cost = np.where(dist < margin, np.inf, 1.0 + 3.0 * np.clip(1.8 - dist, 0, None))
        cost = cost.tolist()
        g, came, heap = {start: 0.0}, {}, [(0.0, start)]
        best, bh = start, 1e9
        while heap:
            _, c = heapq.heappop(heap)
            hh = math.hypot(c[0] - end[0], c[1] - end[1])
            if hh < bh:
                best, bh = c, hh
            if hh < 1.5:
                break
            for a, b, l in NB:
                n = (c[0] + a, c[1] + b)
                if not (0 <= n[0] < NX and 0 <= n[1] < NY):
                    continue
                ng = g[c] + l * cost[n[0]][n[1]]
                if ng < g.get(n, math.inf):
                    g[n] = ng
                    came[n] = c
                    heapq.heappush(heap, (ng + math.hypot(n[0] - end[0], n[1] - end[1]), n))
        if best[0] - start[0] > 8:
            path = [best]
            while path[-1] in came:
                path.append(came[path[-1]])
            return [(i * RES - 0.6, (j - NY // 2) * RES) for i, j in path[::-1]]
    return None


