"""Models, run definitions and numbers read from a run. No GUI code here."""
import math
import numpy as np

D = 180 / math.pi
KB = 0.40                                   # hoop speed -> ball gain (from the kinematics of the ball)
BUILTIN = {"kp": 0.106, "ti": 0.095, "ff": 0.0557}     # speed loop used between the runs and for the kick
REST = {"qz": 5 / D, "hd": 4 / D}           # hoop is held once the ball swing is below about 4 deg
WF, WMAX = 40.0, 10.0                       # speed filter (Hz) and limit of the speed set point (rad/s) in all normal runs
BAND = 5.0                                  # deg, settling band of the ball
U1, U2 = 0.30, 0.50                         # bump test duties
W_SET, L_SLAVE, T_L = 4.0, -0.10, 2.0       # slave test: set point (rad/s), disturbance (duty), when it starts (s)
L_REST, L_DUR = 0.20, 2.0                   # disturbance with the ball at rest: duty, duration (s)
KICK = [(4, .35), (-4, .35), (4, .35)]      # speed set points that bring the ball to a swing of about 50 deg
T_D = 4.0                                   # design test: the disturbance starts here (s)
GOALS = {"ts": 1.3, "peak": 9.0, "turn": 25.0}         # design goals: s, rad/s, deg
KICK_ID = [(4, .30), (-4, .30)]             # smaller kick for the identification


def cmds(d):
    return [f"s {k} {v:.5f}" for k, v in d.items()]


def slave_params(kind, K, kcf=0.0, ti=0.0):
    """firmware parameters of the slave loop"""
    if kind == "off":
        return {"kp": 0.0, "ti": 0.0, "ff": 1 / K}
    return {"kp": kcf, "ti": ti if kind == "PI" else 0.0, "ff": 0.0}


# --------------------------------------------------------------------------- run definitions
# script: list of (seconds from the previous entry, [commands]); "mark" = time zero of the run
def script_bump():
    return [(0, ["z", f"s duty {U1}", "m 1"]), (1.6, ["mark", f"s duty {U2}"]), (1.4, ["x"])]


def script_slave(sl):
    return [(0, ["z", *cmds(sl), "s wref 0", "m 2"]), (.4, ["mark", f"s wref {W_SET}"]), (T_L, [f"dist {L_SLAVE} 2.0"]),
            (2.0, ["s wref 0"]), (.3, ["x"])]


def _kick(seq):
    s = [(0, ["z"])]
    wait = .3
    for w, d in seq:
        s.append((wait, [f"s wref {w}"]))
        wait = d
    return s, wait


def script_free():
    s, w = _kick(KICK_ID)
    return s + [(w, ["mark", "s wref 0"]), (6.0, [])]


def script_master(sl, kct, delay=0.0, smith=None):
    """smith: latency given to the predictor (s) or None"""
    s, w = _kick(KICK)
    p = {**sl, **REST, "kv": kct, "xd": delay, "pred": 0 if smith is None else 1, "lp": smith or 0.0}
    return s + [(w, ["mark", *cmds(p), "m 3"]), (5.0, [])]


def script_rest(sl, kct):
    p = {**sl, "qz": 2 / D, "hd": 0, "kv": kct, "xd": 0, "pred": 0}      # the master loop stays active at rest
    return [(0, ["z", *cmds(p), "m 3"]), (1.0, ["mark", f"dist {L_REST} {L_DUR}"]), (4.0, [])]


def script_design(sl, kct, smith=None):
    """the kick and then the disturbance, in one run"""
    s = script_master(sl, kct, 0.0, smith)[:-1]
    return s + [(T_D, [f"s qz {2 / D:.5f}", "s hd 0", f"dist {L_REST} {L_DUR}"]), (2.6, [])]


def script_live(test, sl, kct=0.0, delay=0.0, smith=None, wset=W_SET, ref=0.0, L=0.0, wf=WF, wmax=WMAX, hold=True, skip=1):
    """live trials: one test with any value changed. test: speed (slave loop only), kick, rest.
    ref (deg) and skip are applied by the camera thread, everything else by the board."""
    dist = [f"dist {L} {L_DUR}"] if L else []
    lim = {"wf": wf, "wmax": wmax}
    if test == "speed":
        return [(0, ["z", *cmds({**sl, **lim}), "s wref 0", "m 2"]), (.4, ["mark", f"s wref {wset}"]), (T_L, dist),
                (2.0, ["s wref 0"]), (.3, ["x"])]
    p = {**sl, **lim, "qz": 0, "hd": 0, "kv": kct, "xd": delay, "pred": 0 if smith is None else 1, "lp": smith or 0.0}
    cam = [f"ref {ref}", f"skip {skip}"]
    if test == "rest":
        if hold: p["qz"] = 2 / D
        return [(0, ["z", *cmds(p), f"skip {skip}", "m 3"]), (1.0, ["mark", f"ref {ref}", *dist]), (4.0, [])]
    if hold: p.update(REST)
    s, w = _kick(KICK)
    return s + [(w, ["mark", *cam, *cmds(p), "m 3"]), (T_D, [*cmds({"qz": 2 / D if hold else 0, "hd": 0}), *dist]), (2.6, [])]


# --------------------------------------------------------------------------- models drawn over the data
def first_order(t, y0, dy, tau):
    return np.where(t > 0, y0 + dy * (1 - np.exp(-np.clip(t, 0, None) / tau)), y0)


def fit_percent(y, m):
    return max(0.0, 100 * (1 - np.linalg.norm(y - m) / np.linalg.norm(y - y.mean())))


def free_model(t, y, wn, zeta, t0=0.1, t1=4.0):
    """damped cosine with the student's wn and zeta; only its size and phase are matched to the data"""
    m = (t >= t0) & (t <= t1) & np.isfinite(y)
    wd = wn * math.sqrt(max(1 - zeta ** 2, 1e-6))
    B = np.c_[np.exp(-zeta * wn * t) * np.cos(wd * t), np.exp(-zeta * wn * t) * np.sin(wd * t)]
    c = np.linalg.lstsq(B[m], y[m], rcond=None)[0]
    f = B @ c
    return f, fit_percent(y[m], f[m])


# --------------------------------------------------------------------------- numbers of a run
def clean(w):
    """the encoder speed can jump for one or two samples when the hoop turns back: median of 7 samples (35 ms)"""
    p = np.pad(w, 3, mode="edge")
    return np.median(np.lib.stride_tricks.sliding_window_view(p, 7), axis=1)


def settle(t, y, band=BAND):
    """time after which |y| stays inside the band; None if it does not"""
    m = t >= 0
    t, y = t[m], y[m]
    o = np.flatnonzero(np.abs(y) > band)
    if not len(o):
        return 0.0
    return None if t[o[-1]] > t[-1] - 0.4 else float(t[o[-1]])


def mean(t, y, a, b):
    m = (t >= a) & (t < b)
    return float(np.nanmean(y[m])) if m.any() else float("nan")


def slave_numbers(t, w):
    y1 = mean(t, w, T_L - .5, T_L - .02)
    m = (t > 0) & (w >= .632 * y1)
    y2 = mean(t, w, T_L + 1.2, T_L + 1.9)
    return {"steady": y1, "t63": float(t[m][0]) if m.any() else float("nan"), "after": y2}


def design_numbers(t, w, th, tb, pb):
    """settling time (None: not before the disturbance), largest hoop speed after the kick, hoop turn caused by the disturbance"""
    m, k, d = tb < T_D, (t > .05) & (t < T_D), t >= T_D
    return {"ts": settle(tb[m], pb[m]), "peak": float(np.abs(clean(w)[k]).max()), "turn": float(np.abs(th[d] - th[d][0]).max()) if d.sum() > 200 else None}


def swing(t, y, a, b):
    m = (t >= a) & (t < b)
    return float(np.nanmax(y[m]) - np.nanmin(y[m])) / 2 if m.any() else float("nan")


# --------------------------------------------------------------------------- root locus of the master loop
def slave_tf(kind, K, tau, kcf=0.0, ti=0.0):
    """(num, den) from the speed set point to the hoop speed"""
    if kind == "off":
        return [1.0], [tau, 1.0]
    if kind == "P":
        return [K * kcf], [tau, 1 + K * kcf]
    return [K * kcf * ti, K * kcf], [tau * ti, ti * (1 + K * kcf), K * kcf]


def master_poly(sl, wn, zeta):
    n, d = sl
    return np.polymul(n, [KB, 0.0]), np.polymul(d, [1.0, 2 * zeta * wn, wn ** 2])


def locus(sl, wn, zeta, kmax=60.0, n=900):
    """closed-loop poles for kct = 0..kmax, branches kept in order"""
    num, den = master_poly(sl, wn, zeta)
    ks = np.r_[0, np.geomspace(.02, kmax, n)]
    out = [np.roots(den)]
    for k in ks[1:]:
        r = list(np.roots(np.polyadd(den, k * num)))
        row = []
        for p in out[-1]:
            i = int(np.argmin([abs(q - p) for q in r]))
            row.append(r.pop(i))
        out.append(np.array(row))
    return ks, np.array(out), np.roots(num), np.roots(den)


def poles_at(sl, wn, zeta, k):
    num, den = master_poly(sl, wn, zeta)
    return np.roots(np.polyadd(den, k * num))
