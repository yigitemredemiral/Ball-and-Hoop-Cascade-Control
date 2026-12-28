"""Draws every result figure of the report and writes the numbers of the text to values.tex.

Data: olcumler/2026-12-26_kaskad, every test three times (file name: test__number.npz).
A graph shows the run with the middle result; the numbers are medians.
"""
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("pdf")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import find_peaks

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE / "../../lab"))
import model as M                                   # run definitions and settling time
from offline import SPEED, Sim                      # simulated setup

DATA = HERE / "../../olcumler/2026-12-26_kaskad"
SECOND = json.loads((HERE / "second_session.json").read_text(encoding="utf-8"))
BALL = json.loads((HERE / "fit_ball.json").read_text())
DEG = 180 / math.pi
BLUE, ORANGE, GREEN, PURPLE, RED, INK, GREY = "#1F62B5", "#C4570C", "#1D7F5C", "#8A3FA0", "#C22F3D", "#1B2430", "#98A2B0"
NAME = {"off": "slave off", "P": "P slave", "PI": "PI slave"}
COLOR = {"off": BLUE, "P": ORANGE, "PI": GREEN}
V = {}                                              # numbers used in the text
plt.rcParams.update({
    "font.family": "serif", "mathtext.fontset": "cm", "font.size": 9, "legend.fontsize": 8, "legend.frameon": False,
    "axes.grid": True, "grid.alpha": .3, "grid.linewidth": .5, "axes.spines.top": False, "axes.spines.right": False,
    "lines.linewidth": 1.4})


# ------------------------------------------------------------------ helpers
def figure(rows, height, ratios=None):
    kw = {"height_ratios": ratios} if ratios else None
    f, ax = plt.subplots(rows, 1, figsize=(6.3, height), sharex=True, gridspec_kw=kw, constrained_layout=True)
    return f, np.atleast_1d(ax)


def save(f, name):
    f.savefig(HERE / f"figs/{name}.pdf")
    plt.close(f)


def load(test):
    """all recorded runs of a test"""
    runs = []
    for path in sorted(DATA.glob(test + "__*.npz")):
        d = np.load(path)
        r = {k: d[k] for k in ("t", "th", "w", "u", "tb", "pb")}      # tb, pb: camera time and ball angle
        r["n"] = json.loads(str(d["numbers"]))
        runs.append(r)
    assert runs, test
    return runs


def middle(runs, key):
    return sorted(runs, key=key)[len(runs) // 2]


def settling(r):
    """time to stay inside 5 deg; 98: not in 5 s, 99: stopped at 75 deg"""
    x = r["n"]["ts"]
    if isinstance(x, str):
        return 98. if x.startswith("not") else 99.
    return x


def settling_text(x):
    return f"{x:.1f} s" if x < 90 else "not in 5 s" if x < 99 else "75$^\\circ$ reached"


def master_run(key, test):
    """writes the settling times of a test to V and returns the middle run"""
    runs = load(test)
    r = middle(runs, settling)
    V[key] = settling_text(settling(r))
    V[key + "all"] = ", ".join("--" if settling(x) > 90 else f"{settling(x):.1f}" for x in runs)
    V[key + "w"] = f"{np.median([np.abs(M.clean(x['w'])[x['t'] > .05]).max() for x in runs]):.1f}"
    return r


def hoop_from_zero(r):
    return r["th"] - r["th"][np.argmin(abs(r["t"]))]


def band(a):
    a.axhspan(-5, 5, color=GREEN, alpha=.1, lw=0)


def simulate(script, ball=True):
    """runs a test of the lab program on the simulated setup"""
    s = Sim(0)
    c = s.c
    c.p["wmax"] = 10.
    s.go(.3)
    if ball:
        c.p.update(M.BUILTIN)
        c.set_mode(SPEED)
        s.go(.3)
    for wait, commands in script:
        s.go(wait)
        for text in commands:
            k = text.split()
            if k[0] == "mark": s.mark()
            elif k[0] == "z": c.zero()
            elif k[0] == "x": c.set_mode(0); c.dist = (0, 0)
            elif k[0] == "m": c.set_mode(int(k[1]))
            elif k[0] == "dist": c.dist = (float(k[1]), c.tick + int(float(k[2]) * 1000))
            elif k[0] == "s": c.p[k[1]] = float(k[2]); c.derive()
    a = s.arr()
    r = dict(t=a[:, 0], th=a[:, 1] * DEG, w=a[:, 2], u=a[:, 4])
    psi = a[:, 6] * DEG
    new = np.r_[True, np.diff(psi) != 0]                              # keep one point per picture
    tb = r["t"][new]
    if c.p["xd"]:
        tb = np.where(tb > .9 * c.p["xd"], tb - c.p["xd"], tb)        # back to the time of the picture
    r["tb"], r["pb"] = r["t"], np.interp(r["t"], tb, psi[new])
    return r


# ------------------------------------------------------------------ preliminary work
def predictions(K, tau, wn, zeta, m):
    """the answers of the preliminary work for a set of values"""
    kP, kI = 4 / K, tau / (K * .05)
    p = {"kP": kP, "kI": kI, "dO": K * .1, "dP": K * .1 / (1 + K * kP)}
    for n, t in (("I", .05), ("O", tau)):                             # PI slave, slave off
        num, den = np.array([m, 0]), np.polymul([t, 1], [1, 2 * zeta * wn, wn**2])
        for k in (4, 8, 12):
            r = np.roots(np.polyadd(den, k * num))
            r = r[np.argmax(r.imag)]                                  # ball pole
            p[f"pole{n}{k}"], p[f"z{n}{k}"] = r, -r.real / abs(r)
        p["lag" + n] = math.degrees(math.atan(wn * t))
        p["delay" + n] = 1000 * (math.pi / 2 - math.atan(wn * t)) / wn
        p["center" + n] = -(1 / t + 2 * zeta * wn) / 2
    return p


def preliminary():
    K, tau, wn, zeta, m = 16., .1, 9., .03, .4
    p = predictions(K, tau, wn, zeta, m)
    acc = wn**2 * 5 / DEG / m
    V.update(pK=K, pT=tau, pwn=wn, pz=zeta, pm=m, pkP=p["kP"], pkI=f"{p['kI']:.3f}", pTn=2 * math.pi / wn,
             pacc=f"{acc:.1f}", pt10=10 / acc)
    for q, k in (("a", 4), ("b", 8), ("c", 12)):
        V["pzid" + q] = zeta + m * k / 2 / wn
        for n in "IO":
            c = p[f"pole{n}{k}"]
            V[f"p{n}re{q}"], V[f"p{n}im{q}"], V[f"p{n}z{q}"] = c.real, c.imag, p[f"z{n}{k}"]
    for n in "IO":
        V["pc" + n], V["pd" + n], V["plag" + n] = f"{p['center' + n]:.1f}", f"{p['delay' + n]:.0f}", f"{p['lag' + n]:.0f}"

    f, ax = plt.subplots(1, 2, figsize=(6.3, 2.7), sharey=True, constrained_layout=True)
    for a, t, title, n in zip(ax, (.05, tau), (r"with PI slave, $\tau^*=0.05$ s", r"slave off, $\tau=0.1$ s"), "IO"):
        num, den = np.array([m, 0]), np.polymul([t, 1], [1, 2 * zeta * wn, wn**2])
        branch = [np.roots(den)]
        for k in np.geomspace(.01, 100, 900):
            r = list(np.roots(np.polyadd(den, k * num)))              # every pole goes to the nearest branch
            branch.append(np.array([r.pop(int(np.argmin([abs(x - b) for x in r]))) for b in branch[-1]]))
        branch = np.array(branch)
        a.plot(branch.real, branch.imag, color=BLUE)
        a.plot(branch[0].real, branch[0].imag, "x", color=INK, ms=7, mew=1.8)
        a.plot([0], [0], "o", mfc="w", color=INK, ms=7)
        for k, c in ((4, GREEN), (8, ORANGE), (12, PURPLE)):
            q = np.roots(np.polyadd(den, k * num))
            a.plot(q.real, q.imag, "s", color=c, ms=4.5, label=f"$k_{{ct}}={k}$")
        a.axvline(p["center" + n], color=INK, lw=.8, ls="--")
        a.text(p["center" + n] - .4, -21, r"$\sigma_c$", ha="right")
        a.set(xlabel="Re $s$", xlim=(-22, 3), ylim=(-23, 23))
        a.set_title(title, size=9)
    ax[0].set_ylabel("Im $s$")
    ax[1].legend(loc="upper left")
    save(f, "locus")


# ------------------------------------------------------------------ measured results
def bump(v):
    def levels(r):
        return M.mean(r["t"], r["w"], -.4, 0), M.mean(r["t"], r["w"], .8, 1.35)

    def gain(r):
        y1, y2 = levels(r)
        return (y2 - y1) / .2

    runs = load("bump")
    r = min(runs, key=lambda x: abs(gain(x) - v["K"]))
    t, w = r["t"], r["w"]
    y1, y2 = levels(r)
    y63 = y1 + .632 * (y2 - y1)
    t63 = float(t[(t > 0) & (w >= y63)][0])
    line = M.first_order(t, y1, v["K"] * .2, v["tau"])
    k = (t > -.4) & (t < 1.35)
    V.update(ey1=y1, ey2=y2, ey63=y63, efit=f"{M.fit_percent(w[k], line[k]):.0f}",
             eKall=", ".join(f"{gain(x):.1f}" for x in runs))
    f, a = figure(2, 2.7, [2.4, 1])
    k = t < 1.35
    a[0].plot(t[k], w[k], color=BLUE, label="measured")
    a[0].plot(t[k], line[k], "--", color=INK, label=f"model, $K={v['K']}$, $\\tau={v['tau']:.3f}$ s")
    a[0].plot([t63], [y63], "o", color=ORANGE, ms=5)
    a[0].legend(loc="lower right")
    a[0].set(ylabel=r"$\omega$ (rad/s)", ylim=(3.5, 8.5))
    a[1].plot(t[k], r["u"][k], color=BLUE)
    a[1].set(ylabel="$u$", xlabel="$t$ (s)", ylim=(.2, .6), xlim=(-.4, 1.35))
    save(f, "bump")


def slave_steps():
    f, a = figure(2, 3.2, [2.4, 1])
    for x in a: x.axvspan(2, 4, color=RED, alpha=.07, lw=0)
    a[0].plot([-.3, 0, 0, 4], [0, 0, 4, 4], "--", color=INK, lw=1)
    for n, kind in (("O", "off"), ("P", "P"), ("I", "PI")):
        runs = load("slave_" + kind)
        q = {k: float(np.median([r["n"][k] for r in runs])) for k in ("steady", "t63", "after")}
        V[f"s{n}ss"], V[f"s{n}t"], V[f"s{n}L"] = q["steady"], f"{1000 * q['t63']:.0f}", q["after"]
        V[f"s{n}d"] = q["steady"] - q["after"]
        r = middle(runs, lambda r: r["n"]["steady"])
        k = r["t"] < 3.95
        a[0].plot(r["t"][k], r["w"][k], color=COLOR[kind], label=NAME[kind])
        a[1].plot(r["t"][k], r["u"][k], color=COLOR[kind])
    a[0].legend(loc="lower right", ncol=3)
    a[0].set(ylabel=r"$\omega$ (rad/s)")
    a[1].set(ylabel="$u$", xlabel="$t$ (s)", xlim=(-.3, 3.95))
    save(f, "slave")


def free_swing(v):
    def peaks(r):
        """first and third peak, two periods apart"""
        t, p = r["tb"], r["pb"]
        k, _ = find_peaks(p, distance=12, height=4)
        k = k[t[k] > .05]
        i, j = k[0], k[2]
        Td, dec = (t[j] - t[i]) / 2, math.log(p[i] / p[j]) / 2
        zeta = dec / math.hypot(2 * math.pi, dec)
        return i, j, Td, dec, zeta, 2 * math.pi / Td / math.sqrt(1 - zeta**2)

    r = min(load("free"), key=lambda x: abs(peaks(x)[4] - v["z"]) + abs(peaks(x)[5] - v["wn"]))
    t, p = r["tb"], r["pb"]
    i, j, Td, dec, zeta, wn = peaks(r)
    line, fit = M.free_model(t, p, wn, zeta)
    V.update(fp1=f"{p[i]:.1f}", fp3=f"{p[j]:.1f}", ft1=t[i], ft3=t[j], fTd=f"{Td:.3f}", fd=f"{dec:.3f}", fz=f"{zeta:.3f}",
             fwn=wn, ffit=f"{fit:.0f}")
    f, (a,) = figure(1, 2.0)
    k = (t > .05) & (t < 4)
    a.plot(t, p, color=BLUE, label="measured")
    a.plot(t[k], line[k], "--", color=INK, label="model")
    a.plot(t[[i, j]], p[[i, j]], "o", color=ORANGE, ms=5)
    a.legend(ncol=2, loc="upper right")
    a.set(xlim=(-.6, 5.5), xlabel="$t$ (s)", ylabel=r"$\psi$ (deg)")
    save(f, "free")
    return wn, zeta


def master(v, wn, zeta):
    f, ax = figure(2, 3.7)
    for a in ax:
        band(a)
        a.set(ylabel=r"$\psi$ (deg)", xlim=(-1, 4.9), ylim=(-62, 74))
    ref = master_run("m0", "master_PI_0")
    ax[0].plot(ref["tb"], ref["pb"], color=GREY, ls="--", lw=1.2, label=r"$k_{ct}=0$")
    for n, kind in (("O", "off"), ("I", "PI")):
        r = master_run(f"m{n}8", f"master_{kind}_8")
        ax[0].plot(r["tb"], r["pb"], color=COLOR[kind], label=f"$k_{{ct}}=8$, {NAME[kind]}")
        slave = M.slave_tf(kind, v["K"], v["tau"], *((0, 0) if kind == "off" else (v["kI"], v["tau"])))
        q = M.poles_at(slave, wn, zeta, 8)
        c = q[np.argmax(q.imag)]
        V["r" + n], V["rz" + n] = f"{c.real:.2f} \\pm j{c.imag:.2f}", -c.real / abs(c)
    for k, c in ((4, BLUE), (8, GREEN), (12, PURPLE), (20, ORANGE)):
        r = master_run(f"mI{k}", f"master_PI_{k}")
        ax[1].plot(r["tb"], r["pb"], color=c, label=f"$k_{{ct}}={k}$")
    ax[0].legend(ncol=3, loc="upper right")
    ax[1].legend(ncol=4, loc="upper right")
    ax[1].set_xlabel("$t$ (s)")
    save(f, "master")
    return ref


def disturbance():
    f, ax = figure(2, 3.1)
    for a in ax: a.axvspan(0, 2, color=RED, alpha=.07, lw=0)
    for n, kind in (("O", "off"), ("I", "PI")):
        runs = load("dist_" + kind)
        V["d" + n + "p"] = f"{np.median([r['n']['psi'] for r in runs]):.1f}"
        V["d" + n + "h"] = f"{np.median([r['n']['hoop'] for r in runs]):.0f}"
        r = middle(runs, lambda r: r["n"]["hoop"])
        ax[0].plot(r["tb"], r["pb"], color=COLOR[kind], label=NAME[kind])
        ax[1].plot(r["t"], hoop_from_zero(r), color=COLOR[kind])
    ax[0].legend(ncol=3, loc="upper right")
    ax[0].set(ylabel=r"$\psi$ (deg)", ylim=(-10, 12))
    ax[1].set(ylabel="hoop angle (deg)", xlabel="$t$ (s)", xlim=(-.8, 3.9))
    save(f, "dist")


def delay():
    f, (a,) = figure(1, 2.2)
    band(a)
    r = middle(load("master_PI_8"), settling)
    a.plot(r["tb"], r["pb"], color=BLUE, lw=1, label="no added delay")
    r = master_run("t80", "delay_80_0")
    a.plot(r["tb"], r["pb"], color=ORANGE, label="+80 ms")
    r = master_run("q140", "delay_80_140")
    a.plot(r["tb"], r["pb"], color=GREEN, label="+80 ms, Smith predictor")
    a.legend(ncol=3, loc="upper right")
    a.set(ylabel=r"$\psi$ (deg)", xlabel="$t$ (s)", xlim=(-1, 4.9), ylim=(-80, 95))
    save(f, "delay")


TRIALS = [("PI", .12, 8, 0), ("PI", .12, 12, 0), ("PI", .2, 12, 0), ("P", .24, 12, 60),       # slave, kcf, kct, theta_m
          ("PI", .12, 12, 60), ("PI", .2, 10, 60), ("PI", .2, 12, 60), ("PI", .2, 14, 60)]
FIRST, FINAL = "design_PI_0.12_8_0", "design_PI_0.12_12_60"


def design(v, ref):
    def numbers(r):
        return M.design_numbers(r["t"], r["w"], r["th"], r["tb"], r["pb"])

    rows = []
    for kind, kc, k, th in TRIALS:
        q = [numbers(r) for r in load(f"design_{kind}_{kc:g}_{k:g}_{th}")]
        met = [sum(x[g] is not None and x[g] <= M.GOALS[g] for g in M.GOALS) for x in q]
        cells = ["/".join("--" if x[g] is None else f"{x[g]:.{d}f}" for x in q) for g, d in (("ts", 2), ("peak", 1), ("turn", 0))]
        ti = "--" if kind == "P" else f"{v['tau']:g}"
        rows.append(" & ".join([kind, f"{kc:g}", ti, str(k), str(th or "off"), *cells, "/".join(map(str, met))]) + r" \\")
    (HERE / "design_table.tex").write_text("\n".join(rows) + "\n\\bottomrule", encoding="utf-8")

    f, a = figure(2, 3.1, [2.4, 1])
    band(a[0])
    for x in a: x.axvspan(4, 6, color=RED, alpha=.07, lw=0)
    k = ref["tb"] < 4
    a[0].plot(ref["tb"][k], ref["pb"][k], "--", color=GREY, lw=1.2, label=r"$k_{ct}=0$")
    for test, c, label in ((FIRST, BLUE, "first trial"), (FINAL, ORANGE, "final design")):
        r = middle(load(test), lambda r: numbers(r)["ts"] or 9)
        a[0].plot(r["tb"], r["pb"], color=c, label=label)
        a[1].plot(r["t"], r["w"], color=c)
    for y in (-M.GOALS["peak"], M.GOALS["peak"]): a[1].axhline(y, color=RED, lw=.9, ls="--")
    a[0].legend(ncol=3, loc="upper right")
    a[0].set(ylabel=r"$\psi$ (deg)", ylim=(-62, 74))
    a[1].set(ylabel=r"$\omega$ (rad/s)", xlabel="$t$ (s)", xlim=(-1, 6.5), ylim=(-12, 12))
    save(f, "design")
    q = numbers(r)
    V.update(gDts=q["ts"], gDpk=f"{q['peak']:.1f}", gDtn=f"{q['turn']:.0f}")


# ------------------------------------------------------------------ measured against simulated
def comparison(v):
    slave = {"off": M.slave_params("off", v["K"]), "P": M.slave_params("P", v["K"], v["kP"]),
             "PI": M.slave_params("PI", v["K"], v["kI"], v["tau"])}
    for n, kind in (("O", "off"), ("P", "P"), ("I", "PI")):
        r = simulate(M.script_slave(slave[kind]), ball=False)
        q = M.slave_numbers(r["t"], r["w"])
        V[f"x{n}ss"], V[f"x{n}L"] = q["steady"], q["after"]
        if kind == "off": step = r
    for key, kind, k in (("x0", "PI", 0), ("xO8", "off", 8), ("xI4", "PI", 4), ("xI8", "PI", 8), ("xI12", "PI", 12), ("xI20", "PI", 20)):
        r = simulate(M.script_master(slave[kind], k))
        s = M.settle(r["tb"], r["pb"])
        V[key] = "--" if s is None else f"{s:.1f}"
        if key == "xI8": kick = r
    for n, kind in (("O", "off"), ("I", "PI")):
        r = simulate(M.script_rest(slave[kind], 8))
        V["x" + n + "h"] = f"{np.abs(hoop_from_zero(r)[r['t'] > 0]).max():.0f}"
        if kind == "off": push = r
    V["xerr"] = f"{100 * max(abs(V[f'x{n}{q}'] / V[f's{n}{q}'] - 1) for n in 'OPI' for q in ('ss', 'L')):.0f}"
    late = simulate(M.script_master(slave["PI"], 8, .08))
    V["xt80"] = f"{np.abs(late['pb']).max():.0f}"
    V["xq140"] = f"{M.settle(*(lambda r: (r['tb'], r['pb']))(simulate(M.script_master(slave['PI'], 8, .08, .14)))):.1f}"
    r = simulate(M.script_design(slave["PI"], 12, .06))
    q = M.design_numbers(r["t"], r["w"], r["th"], r["tb"], r["pb"])
    V.update(xDts=q["ts"], xDpk=f"{q['peak']:.1f}", xDtn=f"{q['turn']:.0f}")

    f, ax = plt.subplots(2, 2, figsize=(6.3, 4.0), constrained_layout=True)
    m1 = middle(load("slave_off"), lambda r: r["n"]["steady"])
    m2 = middle(load("master_PI_8"), settling)
    m3 = middle(load("dist_off"), lambda r: r["n"]["hoop"])
    m4 = middle(load("design_PI_0.12_12_60"), lambda r: M.settle(r["tb"][r["tb"] < 4], r["pb"][r["tb"] < 4]) or 9)
    panels = ((ax[0, 0], (m1["t"], m1["w"]), (step["t"], step["w"]), r"$\omega$ (rad/s)", "Step test, slave off", (-.3, 3.95)),
              (ax[0, 1], (m2["tb"], m2["pb"]), (kick["tb"], kick["pb"]), r"$\psi$ (deg)", r"$k_{ct}=8$, PI slave", (-1, 4.9)),
              (ax[1, 0], (m3["t"], hoop_from_zero(m3)), (push["t"], hoop_from_zero(push)), "hoop angle (deg)", "Disturbance, slave off", (-.8, 3.9)),
              (ax[1, 1], (m4["tb"], m4["pb"]), (r["tb"], r["pb"]), r"$\psi$ (deg)", "Final design", (-1, 6.5)))
    for a, real, sim, y, title, x in panels:
        a.plot(*real, color=BLUE, label="measured")
        a.plot(*sim, "--", color=INK, lw=1.1, label="simulated")
        a.set(ylabel=y, xlim=x)
        a.set_title(title, size=9)
    for a in ax[1]: a.set_xlabel("$t$ (s)")
    ax[0, 1].legend(loc="upper right")
    save(f, "real")


# ------------------------------------------------------------------ assumed values against measured values
def assumed_measured(v, wn, zeta):
    m, th = np.array(BALL["m"]), 1000 * np.array(BALL["delay"])
    V.update(bm=m.mean(), bmlo=m.min(), bmhi=m.max(), bth=f"{th.mean():.0f}", bthlo=f"{th.min():.0f}", bthhi=f"{th.max():.0f}")
    before, after = predictions(16., .1, 9., .03, .4), predictions(v["K"], v["tau"], wn, zeta, m.mean())
    for tag, p in (("ca", before), ("cm", after)):
        for k, d in (("kP", 3), ("kI", 3), ("dO", 2), ("dP", 2), ("zO8", 2), ("zI8", 2), ("delayO", 0), ("delayI", 0)):
            V[tag + k] = f"{p[k]:.{d}f}"


def main():
    v = json.loads((DATA / "values.json").read_text())                # K, tau, gains, wn, zeta of the session
    V.update(eK=f"{v['K']:.1f}", eT=f"{v['tau']:.3f}", ekP=f"{v['kP']:.3f}", ekI=f"{v['kI']:.3f}")
    V.update(gts=f"{M.GOALS['ts']:g}", gpk=f"{M.GOALS['peak']:g}", gtn=f"{M.GOALS['turn']:g}")
    preliminary()
    bump(v)
    slave_steps()
    wn, zeta = free_swing(v)
    ref = master(v, wn, zeta)
    disturbance()
    delay()
    design(v, ref)
    comparison(v)
    assumed_measured(v, wn, zeta)
    V.update(SECOND)
    lines = [f"\\expandafter\\def\\csname v@{k}\\endcsname{{{x if isinstance(x, str) else format(x, '.2f')}}}" for k, x in V.items()]
    (HERE / "values.tex").write_text("% generated by figures.py\n" + "\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
