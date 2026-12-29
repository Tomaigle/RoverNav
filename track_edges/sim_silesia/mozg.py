# drzewo behawioralne jazdy wg tablicy (biblioteka py_trees, splintered-reality, licencja BSD)
# wejscie: obraz z kamery, punkty z glebi, znak STOP, linia STOP, predkosc i obrot (odometria), GPS
# wyjscie: predkosc [m/s], obrot [rad/s, dodatni = w prawo] i nazwa galezi, ktora prowadzi
import math
import numpy as np
import py_trees
from py_trees.common import Status
import algo, follow2
from algo import w, Ctx, CAMX, LEFT, RIGHT

OFFSET = 3.5            # odleglosc od lewej linii [m]
STOP_PAUZA = 5.0        # czas postoju na STOP [s]
# odcinki przy rozjazdach: biale linie innych drog przecinaja tu nasz tor, wiec jedzie sie po trasie z mapy
SKRZYZOWANIA = [(f - 55, f + 10) for f in w.forks]


class Nav(algo.MapNav):
    # mapa jak dotad, ale pojedyncza klatka nie moze skokiem przestawic pozycji (linie innej drogi)
    odrzucone = 0
    klatki = 0

    def update(self, rows):
        e, P = self.e_full.copy(), self.P.copy()
        super().update(rows)
        self.klatki += 1
        skok = math.hypot(*(self.e_full[:2] - e[:2]))
        obrot = abs(math.degrees(self.e_full[2] - e[2]))
        if self.klatki > 25 and (skok > 0.5 or obrot > 1.5) and self.odrzucone < 50:
            self.e_full, self.P = e, P
            self.e = self.e_full[:3]
            self.odrzucone += 1
        else:
            self.odrzucone = 0

    def lokalnie(self, q):
        d = q - self.e[:2]
        c, s = math.cos(self.e[2]), math.sin(self.e[2])
        return np.stack((d @ (c, s), d @ (-s, c)), -1)


class Galaz(py_trees.behaviour.Behaviour):
    def __init__(self, nazwa, warunek, akcja):
        super().__init__(nazwa)
        self.warunek, self.akcja = warunek, akcja

    def update(self):
        if not self.warunek():
            return Status.FAILURE
        self.akcja()
        return Status.SUCCESS


class Mozg:
    def __init__(self, i, rng, cfg, predkosc=2.0, bez_mapy=False, pelzanie_m=5.0, pelzanie_v=0.4, wariant=None):
        self.rng, self.predkosc = rng, predkosc
        # A: nic nie wiemy, B: znamy trase bez miejsc STOP, C: trasa i miejsca STOP
        self.wariant = wariant or ("A" if bez_mapy else "C")
        bez_mapy = self.wariant == "A"
        # bez mapy: po zgubieniu linii auto pelznie najwyzej pelzanie_m metrow i szuka linii
        self.bez_mapy, self.pelzanie_m, self.pelzanie_v = bez_mapy, pelzanie_m, pelzanie_v
        self.przepelzl = 0.0
        self.slad = np.empty((0, 2))        # ostatnia dobra linia, przesuwana odometria
        self.nav = Nav(i, rng, cfg)
        self.drv = follow2.Driver()
        self.mem = np.empty((0, 2))
        self.strona = 0
        self.kierowca = False
        self.v = self.rate = 0.0
        self.sign_at, self.sign_frames, self.stop_at, self.wait_until, self.last_stop = -100.0, 0, None, None, -100.0
        self.by_sign = False
        self.dobre = 0
        self.gps_off = np.zeros(2)
        self.stoi_od = None
        self.stop_done = None
        root = py_trees.composites.Selector("Kto prowadzi", memory=False)
        co = py_trees.composites.Selector("Co teraz", memory=False)
        co.add_children([
            Galaz("STOP", lambda: self.stop_at is not None or self.wait_until is not None, self.a_stop),
            Galaz("Pacholki", lambda: self.blokuje is not None and self.zrodlo != "brak", self.a_omijaj),
            Galaz("Pelzanie", lambda: self.zrodlo == "brak", self.a_pelzaj),
            Galaz("Bez obrazu", lambda: self.zrodlo == "mapa", self.a_bez_obrazu),
            Galaz("Niepewnie", lambda: self.zrodlo == "niepewne", self.a_niepewnie),
            Galaz("Jazda", lambda: self.zrodlo == "kamera", self.a_jazda)])
        root.add_children([Galaz("Kierowca przejmuje", lambda: self.kierowca, self.a_stoj), co, Galaz("Stoj", lambda: True, self.a_stoj)])
        self.tree = py_trees.trees.BehaviourTree(root)

    # ---- ocena danych ----
    def rozjazd(self):
        # o ile linia sledzona przez kamere rozni sie od lewej linii z mapy (m, do 9 m przed autem)
        q = self.nav.lokalnie(LEFT[np.arange(self.nav.i - 3, self.nav.i + 16) % w.N])
        xs = np.array((3.0, 5.0, 7.0, 9.0))
        o = np.argsort(q[:, 0])
        mapa = np.interp(xs + CAMX, q[o, 0], q[o, 1])
        return float(np.max(np.abs(np.polyval(self.drv.coef, xs) - mapa)))

    def zasiej(self):
        # po utracie linii kamera szuka ich tam, gdzie spodziewa sie ich mapa
        q = self.nav.lokalnie(LEFT[np.arange(self.nav.i, self.nav.i + 13) % w.N])
        q = q[q[:, 0] > 0]
        if len(q) >= 4:
            self.drv.coef = np.polyfit(q[:, 0] - CAMX, q[:, 1], 2)
            self.drv.mem = np.empty((0, 2))

    def trasa(self):
        if self.zrodlo == "kamera":
            a, b, c = self.drv.coef
            xs = np.arange(1.0, 11.0)
            cy = a * xs * xs + b * xs + c
            linie = np.concatenate((np.stack((xs, cy), 1), np.stack((xs, cy - self.drv.lane.width), 1)))
            return np.stack((xs, cy - 4.0), 1), np.concatenate((linie, linie + (0.5, 0))), (10.0, float(cy[-1] - 4.0))
        ix = np.arange(self.nav.i - 2, self.nav.i + 15) % w.N
        linie = self.nav.lokalnie(np.vstack((LEFT[ix], RIGHT[ix])))
        return np.array([self.nav.path(k) for k in range(1, 11)]), linie, self.nav.path(11)

    def po_mapie(self, v_max):
        # punkt na trasie z mapy; w ciasnym zakrecie patrz blizej, zeby nie scinac
        krzywa = np.abs(w.CURV[np.arange(self.nav.i, self.nav.i + 9) % w.N]).max()
        tx, ty = self.nav.path(4 if krzywa > 0.03 else 5)
        return algo.pursue(tx, ty, v_max)

    # ---- akcje ----
    def a_stoj(self):
        self.out = (0.0, 0.0)

    def a_jazda(self):
        self.out = self.drv.cmd

    def a_niepewnie(self):
        self.out = self.po_mapie(1.6)

    def a_bez_obrazu(self):
        self.out = self.po_mapie(1.0)

    def przed_autem(self, zasieg=2.5, pol=0.8):
        # cokolwiek w pasie przed autem (punkty z glebi, takze zapamietane)
        p = self.mem
        return bool(len(p) and np.any((p[:, 0] > 0) & (p[:, 0] < zasieg) & (np.abs(p[:, 1]) < pol)))

    def a_pelzaj(self):
        if self.przepelzl >= self.pelzanie_m or self.przed_autem():
            self.out = (0.0, 0.0)
            return
        dalej = self.slad[(self.slad[:, 0] > 0) & (np.hypot(self.slad[:, 0], self.slad[:, 1]) > 3.0)]
        rate = algo.pursue(*dalej[0], self.pelzanie_v)[1] if len(dalej) else 0.0
        self.out = (self.pelzanie_v, rate)

    def prowadz(self):
        {"brak": self.a_pelzaj, "kamera": self.a_jazda, "niepewne": self.a_niepewnie, "mapa": self.a_bez_obrazu}[self.zrodlo]()

    def a_omijaj(self):
        route, linie, cel = self.trasa()
        seen, blok = self.blokuje
        cel = (min(cel[0], 11.0), cel[1])
        path = None
        if self.strona:
            far = blok[blok[:, 0] > 1.0]
            plot = [far - (0.0, self.strona * k) for k in np.arange(0.3, 3.1, 0.3)]
            path = algo.astar(np.concatenate([seen] + plot), linie, cel)
        if not path:
            path = algo.astar(seen, linie, cel)
            if path:
                bx, by = np.median(blok, 0)
                _, py = min(path, key=lambda q: abs(q[0] - bx))
                self.strona = 1 if py > by else -1
        if path:
            self.path = path
            qx, qy = next((q for q in path if math.hypot(*q) > 3.0), path[-1])
            self.out = algo.pursue(qx, qy, 1.5)
        else:
            self.out = (0.0, 0.0)

    def a_stop(self):
        if self.wait_until is not None:
            self.out = (0.0, 0.0)
            if self.t >= self.wait_until and self.v < 0.05:
                self.stop_done = dict(znak_wykryty=self.by_sign, klatki_ze_znakiem=self.sign_frames, t=round(self.t, 1))
                self.wait_until, self.stop_at, self.sign_frames, self.last_stop = None, None, 0, self.done
            return
        if self.blokuje is not None:
            self.a_omijaj()
        else:
            self.prowadz()
        v, rate = self.out
        left = self.stop_at - self.done
        v = min(v, math.sqrt(max(0.0, 2 * 0.6 * left)))
        if left < 0.15 or (left < 0.6 and self.v < 0.25):
            self.wait_until, v = self.t + STOP_PAUZA, 0.0
        self.out = (v, rate)

    # ---- jeden krok ----
    def step(self, t, done, dt, v, rate, cam, pts, znak, linia_d, gps):
        self.t, self.done, self.v = t, done, v
        self.stop_done, self.path = None, None
        self.mem = np.concatenate((algo.move(self.mem, v, -rate, dt), pts)) if len(self.mem) else pts
        self.mem = self.mem[(self.mem[:, 0] > -1) & (self.mem[:, 0] < 12)]
        if len(self.mem) > 200:
            self.mem = self.mem[np.unique(np.round(self.mem / 0.25).astype(int), axis=0, return_index=True)[1]]
        Ctx.pts = self.mem
        nav, drv = self.nav, self.drv
        if len(self.slad):
            self.slad = algo.move(self.slad, v, -rate, dt)
        nav.predict(v, rate, dt)
        self.rows = algo.follow2.candidates(cam, follow2.P)
        skrzyz = not self.bez_mapy and any((nav.i - a) % w.N <= b - a for a, b in SKRZYZOWANIA)
        if not skrzyz:
            nav.update(self.rows)
        drv.frame(t, cam)
        wiek = 99.0 if drv.lane.last is None else t - drv.lane.last
        rozjazd = self.rozjazd() if wiek < 0.3 else 99.0
        self.dobre = self.dobre + 1 if wiek < 0.3 and rozjazd < 1.6 else 0
        if skrzyz:
            self.zrodlo, self.dobre = "niepewne", 0
        elif wiek > 1.0:
            self.zrodlo = "mapa"
        elif self.dobre >= (1 if getattr(self, "zrodlo", "mapa") == "kamera" else 4):
            self.zrodlo = "kamera"
        else:
            self.zrodlo = "niepewne"
        if self.bez_mapy:
            self.zrodlo = "kamera" if wiek <= 1.0 else "brak"
        if self.zrodlo == "kamera":
            self.przepelzl = 0.0
            if wiek < 0.3:
                a, b, c = drv.coef
                xs = np.arange(1.0, 13.0)
                self.slad = np.stack((xs, a * xs * xs + b * xs + c - OFFSET), 1)
        elif self.zrodlo == "brak":
            self.przepelzl += v * dt
            q = self.slad[self.slad[:, 0] > 0]
            if len(q) >= 4:                 # kamera szuka linii tam, gdzie powinna byc
                drv.coef = np.polyfit(q[:, 0] - CAMX, q[:, 1] + OFFSET, 2)
                drv.mem = np.empty((0, 2))
        elif skrzyz or wiek > 1.0 or rozjazd >= 1.6:
            self.zasiej()
        # GPS: poprawka z kamery zapamietywana, gdy linie sa dobre; uzywana, gdy obrazu nie ma
        # slaba poprawka GPS pilnuje glownie polozenia wzdluz toru, ktorego linie na prostej nie widza
        if gps is not None:
            if self.zrodlo == "kamera":
                self.gps_off += 0.05 * (gps - nav.e[:2] - self.gps_off)
            if t > 10:
                R = 3.0 if self.zrodlo == "mapa" else 6.0
                K = nav.P[:, :2] @ np.linalg.inv(nav.P[:2, :2] + np.eye(2) * R ** 2)
                nav.e_full = nav.e_full + K @ (gps - self.gps_off - nav.e_full[:2])
                nav.P = nav.P - K @ nav.P[:2, :]
                nav.e = nav.e_full[:3]
        # STOP
        if znak is not None:
            self.sign_at = done
            self.sign_frames += 1
        s_i = min(w.STOPS, key=lambda k: (k - nav.i) % w.N)
        do_stopu = (s_i - nav.i) % w.N if self.wariant == "C" else 999
        if linia_d is not None and linia_d < 9 and done - self.last_stop > 30 and self.wait_until is None and (done - self.sign_at < 25 or do_stopu < 25):
            self.stop_at = done + linia_d + CAMX - 0.5 - 0.6
            self.by_sign = done - self.sign_at < 25
        elif self.stop_at is None and done - self.last_stop > 30 and done - self.sign_at < 10 and do_stopu <= 2:
            self.stop_at, self.by_sign = done + 0.5, True      # znak widziany, linii nie ma: odleglosc z mapy
        elif self.stop_at is None and done - self.last_stop > 30 and do_stopu <= 6:
            # C: kamera nie widzi ani linii, ani znaku: miejsce STOP z mapy, cel 1,5 m przed linia
            self.stop_at, self.by_sign = done + max(0.0, do_stopu - 2.0), False
        # przeszkoda na drodze
        self.blokuje = None
        seen = self.mem[self.mem[:, 0] > -0.5]
        ahead = seen[(seen[:, 0] > 0) & (seen[:, 0] < 9)]
        if len(ahead):
            route = self.trasa()[0]
            d = np.hypot(*(ahead[:, None] - route[None]).transpose(2, 0, 1)).min(1)
            if d.min() < 1.8:
                self.blokuje = (seen, ahead[d < 1.8])
        if self.blokuje is None:
            self.strona = 0
        self.tree.tick()
        cv, cr = self.out
        # lagodne zwalnianie juz od zauwazenia znaku (zanim kamera zobaczy linie z bliska)
        if done - self.sign_at < 6 and done - self.last_stop > 30 and do_stopu < 15:
            cv = min(cv, max(1.0, math.sqrt(2 * 0.25 * do_stopu)))
        elif self.wariant != "C" and done - self.sign_at < 6 and done - self.last_stop > 30:
            cv = min(cv, 1.2)          # bez mapy STOP-ow zwalniamy po samym znaku
        # straznik postoju: poza STOP auto nie moze stac (regulamin: max 30 s)
        if v < 0.05 and self.wait_until is None and t > 5 and not self.bez_mapy:
            self.stoi_od = t if self.stoi_od is None else self.stoi_od
            if t - self.stoi_od > 6:
                self.mem, self.strona = np.empty((0, 2)), 0        # zapomnij stare punkty
            if t - self.stoi_od > 10 and not (len(pts) and np.any((pts[:, 0] < 2.0) & (np.abs(pts[:, 1]) < 0.6))):
                _, cr = self.po_mapie(0.5)
                cv = 0.5
        else:
            self.stoi_od = None
        tip = self.tree.tip()
        self.wezel = tip.name if tip else "-"
        return cv, cr
