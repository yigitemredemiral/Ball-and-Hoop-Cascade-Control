"""Runs a test on the simulated setup faster than real time (used to check the experiment and to draw expected results)."""
import math
import numpy as np
from plant import Core, Plant, DT, OFF, DUTY, SPEED, BALL
D = 180 / math.pi
KICK = [(4, .35), (-4, .35), (4, .35)]
BUILTIN = dict(kp=.106, ti=.095, ff=.0557)


class Sim:
    def __init__(s, seed=0, fps=30, lat=.06, noise=.25 / D, **pl):
        s.c = Core(Plant(**pl)); s.fps, s.noise, s.lat = fps, noise, lat
        s.r = np.random.default_rng(seed); s.hist = []; s.rows = []; s.next = 0.; s.id = 0

    def set(s, **k): s.c.p.update(k); s.c.derive()

    def go(s, sec):
        c = s.c
        for _ in range(int(round(sec / DT))):
            c.hb = c.tick; t = c.tick * DT; s.hist.append(c.pl.psi)
            if t >= s.next:
                s.next += 1 / s.fps; i = len(s.hist) - 1 - int(s.lat / DT); s.id += 1
                c.ball(s.hist[max(i, 0)] + s.r.normal(0, s.noise), s.id)
            c.step()
            if c.tick % 5 == 0:
                s.rows.append((c.tick * DT, c.theta, c.w_f, c.wr if c.mode >= SPEED else np.nan, c.u, c.duty, c.psi_m, c.mode, c.flags, c.pl.psi, c.pl.w))

    def mark(s): s.t0 = s.c.tick * DT; return s

    def kick(s):
        s.set(**BUILTIN); s.set(wref=0.); s.c.set_mode(SPEED); s.go(.5); s.c.zero()
        for w, d in KICK: s.set(wref=w); s.go(d)

    def arr(s):
        a = np.array(s.rows); a[:, 0] -= getattr(s, 't0', 0); return a
