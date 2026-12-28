"""Ball and hoop: simulated setup plus a line-by-line Python copy of the firmware 1.5 control loop (1 kHz).

Core.step() advances 1 ms. The plant numbers were fitted to the runs recorded on the real setup in December 2026.
"""
import math
from collections import deque

DT = 1e-3
OFF, DUTY, SPEED, BALL = 0, 1, 2, 3
F_MEAS, F_HB, F_SENSOR, F_OVER, F_VALID, F_PRED, F_SAT, F_PULSE, F_DIST = (1 << i for i in range(9))
Q = 2 * math.pi / 336                      # encoder: 336 counts per hoop turn


class Plant:
    """Motor with friction, hoop, rolling ball."""

    def __init__(self, K=16.3, tau=0.102, fric=0.04, stick=0.108, mb=0.54, mc=83.4, me=0.376, roll=0.51):
        self.K, self.tau, self.fric, self.stick = K, tau, fric, stick
        self.mb, self.mc, self.me, self.roll = mb, mc, me, roll
        self.w = self.th = self.psi = self.dpsi = 0.0

    def step(self, u, on=True):
        w = self.w
        if not on:
            u = 0.0
        if w == 0.0 and abs(u) <= self.stick:
            dw = 0.0
        else:
            s = math.copysign(1.0, w if w else u)
            dw = (self.K * (u - self.fric * s) - w) / self.tau
            if w and (w + DT * dw) * w < 0 and abs(u) <= self.stick:      # friction stops the hoop
                dw = -w / DT
        r = self.dpsi - w
        dd = -self.mb * r - self.roll * math.tanh(r / 0.05) - self.mc * math.sin(self.psi) + self.me * dw
        self.dpsi += DT * dd
        self.psi += DT * self.dpsi
        self.w = w + DT * dw
        if abs(self.w) < 1e-9:
            self.w = 0.0
        self.th += DT * self.w


class Core:
    """Firmware logic on top of a Plant."""

    N = 512
    DEFAULTS = dict(duty=0.0, wref=0.0, kp=0.106, ti=0.095, ff=0.0557, wf=40.0, wmax=13.0, amax=300.0, kv=8.0, kth=0.0,
                    lp=0.03, xd=0.0, pred=0.0, qz=0.0, hd=0.0, mb=0.335, mc=82.5, me=0.403)

    def __init__(self, plant=None):
        self.pl = plant or Plant()
        self.p = dict(self.DEFAULTS)
        self.tick = self.hb = self.meas_tick = 0
        self.mode = self.flags = 0
        self.th0 = self.theta = self.w_f = 0.0
        self.cnt = 0
        self.edges = deque([(-10.0, 0)] * 3, 3)
        self.pi = self.wr = self.duty = 0.0
        self.pulse = self.dist = (0.0, 0)
        self.wh, self.xh, self.zh = ([0.0] * self.N for _ in range(3))
        self.x1 = self.x2 = self.o1 = self.o2 = 0.0
        self.mq = deque()
        self.psi_m = self.psi_h = self.dpsi_h = 0.0
        self.mid, self.g, self.hold = 0, 1.0, False
        self.derive()

    def derive(self):
        p = self.p
        self.alpha = 1 - math.exp(-2 * math.pi * p["wf"] * DT)
        self.L = min(self.N - 1, int(round(p["lp"] * 1000)))
        a = (1.0, 0.0, 0.0, 1.0)
        c, b = -p["mc"] * DT, 1 - p["mb"] * DT
        for _ in range(self.L):
            a = (a[0] + DT * a[2], a[1] + DT * a[3], c * a[0] + b * a[2], c * a[1] + b * a[3])
        self.phi = a
        self.xd = int(round(p["xd"] * 1000))

    def set_mode(self, m):
        self.flags &= ~0x0F
        self.pi, self.wr, self.hold = 0.0, self.w_f, False
        if m >= BALL:
            self.meas_tick = self.tick
        self.mode = m

    def zero(self):
        self.th0 = self.cnt * Q
        self.x1 = self.x2 = self.o1 = self.o2 = 0.0

    def ball(self, psi, mid=0):
        """camera measurement: angle in rad or None"""
        self.mq.append((self.tick, psi, mid))

    def speed(self):
        (t0, d0), (t1, d1), (t2, d2) = self.edges[2], self.edges[1], self.edges[0]
        now = self.tick * DT
        if d0 == 0 or d0 != d1 or now - t0 > 0.5:
            return 0.0
        per = (t0 - t2) / 2 if d2 == d1 else t0 - t1
        el = now - t0
        if el > 1.3 * per:
            per = el
        return d0 * Q / max(per, 1e-4)

    def step(self):
        p, pl = self.p, self.pl
        self.tick += 1
        t = self.tick
        th_old = pl.th
        pl.step(self.duty, self.mode != OFF)
        # ---- encoder with edge times
        c = math.floor(pl.th / Q)
        if c != self.cnt:
            d = 1 if c > self.cnt else -1
            edge = (max(c, self.cnt)) * Q
            f = (edge - th_old) / (pl.th - th_old) if pl.th != th_old else 1.0
            self.edges.append(((t - 1 + min(max(f, 0), 1)) * DT, d))
            self.cnt = c
        self.theta = self.cnt * Q - self.th0
        self.w_f += self.alpha * (self.speed() - self.w_f)
        w = self.w_f
        # ---- ball model
        k = t % self.N
        d1 = self.x2 + p["me"] * w
        self.x2 += DT * (-p["mc"] * self.x1 - p["mb"] * self.x2 + p["mb"] * (1 - p["me"]) * w)
        self.x1 += DT * d1
        self.wh[k], self.xh[k], self.zh[k] = w, self.x1, self.x2
        oz = self.o2
        self.o2 += DT * (-p["mc"] * self.o1 - p["mb"] * self.o2)
        self.o1 += DT * oz
        # ---- camera measurements, after the extra delay
        while self.mq and t - self.mq[0][0] >= self.xd:
            _, ps, self.mid = self.mq.popleft()
            if ps is None:
                self.flags &= ~F_VALID
                continue
            self.psi_m = ps
            j = (t - self.L) % self.N
            r = ps - self.xh[j] - self.o1
            self.o1 += 0.91 * r
            self.o2 += 13.2 * r
            ph, dph = ps, self.zh[j] + self.o2 + p["me"] * self.wh[j]
            if p["pred"] > 0.5 and self.L > 0:
                a = self.phi
                ph = self.x1 + a[0] * self.o1 + a[1] * self.o2
                dph = self.x2 + a[2] * self.o1 + a[3] * self.o2 + p["me"] * w
                self.flags |= F_PRED
            else:
                self.flags &= ~F_PRED
            self.psi_h, self.dpsi_h = ph, dph
            a2 = ph * ph + dph * dph / p["mc"]
            self.g = a2 / (a2 + p["qz"] ** 2) if p["qz"] > 0 else 1.0
            self.hold = p["hd"] > 0 and a2 < (4 if self.hold else 1) * p["hd"] ** 2
            self.meas_tick = t
            self.flags |= F_VALID
        # ---- safety
        if self.mode:
            if t - self.hb > 1000:
                self.mode = OFF; self.flags |= F_HB
            if self.mode >= BALL and t - self.meas_tick > 250:
                self.mode = OFF; self.flags |= F_MEAS
            if abs(w) > 25:
                self.mode = OFF; self.flags |= F_OVER
        # ---- controllers
        u, m = 0.0, self.mode
        if m == DUTY:
            u = p["duty"]
        elif m >= SPEED:
            r = p["wref"] if m == SPEED else (0.0 if self.hold else -p["kv"] * self.g * self.psi_h - p["kth"] * self.theta)
            if self.pulse[1] > t:
                r += self.pulse[0]; self.flags |= F_PULSE
            else:
                self.flags &= ~F_PULSE
            r = min(max(r, -p["wmax"]), p["wmax"])
            dm = p["amax"] * DT
            self.wr += min(max(r - self.wr, -dm), dm)
            e = self.wr - w
            u = p["ff"] * self.wr + p["kp"] * (e + (self.pi / p["ti"] if p["ti"] >= 0.001 else 0.0))
            if abs(u) < 0.95 or u * e < 0:
                self.pi += e * DT
        self.u = min(max(u, -0.95), 0.95)                     # controller output, before the disturbance
        if m and self.dist[1] > t:
            u += self.dist[0]; self.flags |= F_DIST
        else:
            self.flags &= ~F_DIST
        self.duty = min(max(u, -0.95), 0.95) if m else 0.0
        self.flags = self.flags | F_SAT if abs(u) >= 0.95 else self.flags & ~F_SAT
