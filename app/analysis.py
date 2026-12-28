"""Turns recorded runs into numbers and figures, so students do no post-processing during the lab."""
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 110})
DEG = 180 / math.pi
MODES = {0: "off", 1: "duty", 2: "speed", 3: "C1", 4: "C2", 5: "C3", 6: "sine"}


def to_arrays(rows):
    """rows: list of telemetry tuples -> dict of numpy arrays in SI units, t from 0."""
    a = np.array(rows, dtype=float)
    if len(a) == 0:
        return None
    t = (a[:, 0] - a[0, 0]) / 1000.0
    d = dict(t=t, th=a[:, 1] / 1000, w=a[:, 2] / 1000, wr=a[:, 3] / 1000, du=a[:, 4] / 1000,
             pm=a[:, 5] / 1000, ph=a[:, 6] / 1000, dph=a[:, 7] / 1000, mode=a[:, 8].astype(int),
             flags=a[:, 9].astype(int), id=a[:, 10].astype(int))
    d["valid"] = (d["flags"] & 0x10) > 0
    return d


def save_csv(d, path):
    cols = ["t", "th", "w", "wr", "du", "pm", "ph", "dph", "mode", "flags", "id"]
    hdr = "t_s,theta_rad,omega_rad_s,omega_ref_rad_s,duty,psi_meas_rad,psi_hat_rad,dpsi_hat_rad_s,mode,flags,frame_id"
    np.savetxt(path, np.column_stack([d[c] for c in cols]), delimiter=",", header=hdr, comments="",
               fmt=["%.3f"] + ["%.5f"] * 7 + ["%d"] * 3)


def frame_rate(d):
    ids = d["id"]
    ch = np.count_nonzero(np.diff(ids) != 0)
    return ch / max(d["t"][-1], 1e-3)


def settle(t, psi, t0, band_deg=2.0):
    """Last time |psi| leaves the band, measured from t0. inf if it never settles."""
    m = t >= t0
    tt, pp = t[m], np.abs(psi[m]) * DEG
    out = np.where(pp > band_deg)[0]
    if len(out) == 0:
        return 0.0
    if out[-1] >= len(tt) - 3:
        return math.inf
    return tt[out[-1]] - t0


def _fig(n=2, h=4.2):
    fig, ax = plt.subplots(n, 1, figsize=(7, h), sharex=True)
    return fig, np.atleast_1d(ax)


def _done(fig, ax):
    ax[-1].set_xlabel("t [s]")
    fig.tight_layout()
    return fig


# ---------------------------------------------------------------- Part A
def sensor_noise(d):
    th = d["th"] - d["th"].mean()
    res = {"theta noise (std) [deg]": th.std() * DEG,
           "speed noise (std) [rad/s]": d["w"].std(),
           "ball angle noise (std) [deg]": d["pm"][d["valid"]].std() * DEG if d["valid"].any() else float("nan"),
           "camera frame rate [fps]": frame_rate(d)}
    fig, ax = _fig(3, 5)
    ax[0].plot(d["t"], d["th"] * DEG); ax[0].set_ylabel("theta [deg]")
    ax[1].plot(d["t"], d["w"]); ax[1].set_ylabel("omega [rad/s]")
    ax[2].plot(d["t"], d["pm"] * DEG); ax[2].set_ylabel("psi_m [deg]")
    return res, _done(fig, ax)


def latency(d):
    """Marker on the hoop: the camera angle is the hoop angle seen L seconds late."""
    t, th, pm = d["t"], d["th"], d["pm"]
    v = d["valid"]
    if v.sum() < 20:
        return {"error": "marker not seen"}, None
    t1 = np.arange(t[0], t[-1], 0.001)
    thi = np.interp(t1, t, th - th.mean())
    pmi = np.interp(t1, t[v], pm[v] - pm[v].mean())
    best, lag = -1e9, 0
    for L in range(0, 300):
        c = np.dot(thi[: len(thi) - L], pmi[L:])
        if c > best:
            best, lag = c, L
    Lms = lag
    gain = np.std(pmi) / max(np.std(thi), 1e-9)
    res = {"latency L [ms]": float(Lms), "frame rate [fps]": frame_rate(d), "camera/encoder gain": gain}
    fig, ax = _fig(1, 3)
    ax[0].plot(t1, thi * DEG, label="theta (encoder)")
    ax[0].plot(t1, pmi * DEG, label="marker (camera)")
    ax[0].plot(t1 + Lms / 1000, thi * DEG, "--", lw=0.8, label=f"theta shifted by {Lms} ms")
    ax[0].set_ylabel("angle [deg]"); ax[0].legend(loc="upper right"); ax[0].set_xlim(t1[0], min(t1[-1], t1[0] + 4))
    return res, _done(fig, ax)


# ---------------------------------------------------------------- Part B
def bump(d, steps):
    """steps: list of (t_start, t_end, duty)."""
    rows, dss, wss = [], [], []
    fig, ax = _fig(2, 4.5)
    ax[0].plot(d["t"], d["w"], lw=0.8); ax[0].set_ylabel("omega [rad/s]")
    ax[1].plot(d["t"], d["du"]); ax[1].set_ylabel("duty")
    for (t0, t1, du) in steps:
        m0 = (d["t"] > t0 - 0.3) & (d["t"] < t0)
        m1 = (d["t"] > t1 - 0.5) & (d["t"] < t1)
        w0, w1 = d["w"][m0].mean(), d["w"][m1].mean()
        K = (w1 - w0) / du
        target = w0 + 0.632 * (w1 - w0)
        mm = (d["t"] >= t0) & (d["t"] < t1)
        tt, ww = d["t"][mm], d["w"][mm]
        idx = np.where(ww >= target)[0] if w1 > w0 else np.where(ww <= target)[0]
        tau = tt[idx[0]] - t0 if len(idx) else float("nan")
        idx0 = np.where(np.abs(ww - w0) > 0.05 * abs(w1 - w0))[0]
        dead = tt[idx0[0]] - t0 if len(idx0) else float("nan")
        rows.append((du, w1, K, tau, dead))
        dss.append(du); wss.append(w1)
        ax[0].axhline(target, color="gray", lw=0.5, ls=":")
    p = np.polyfit(dss, wss, 1) if len(dss) >= 2 else (float("nan"), float("nan"))
    res = {}
    for (du, w1, K, tau, dead) in rows:
        res[f"duty {du:.2f}: omega_ss [rad/s]"] = w1
        res[f"duty {du:.2f}: K_m [rad/s per duty]"] = K
        res[f"duty {du:.2f}: tau_m [ms]"] = tau * 1000
        res[f"duty {du:.2f}: dead time [ms]"] = dead * 1000
    res["slope of omega_ss vs duty [rad/s]"] = p[0]
    res["dead zone (duty where omega_ss = 0)"] = -p[1] / p[0] if p[0] else float("nan")
    return res, _done(fig, ax)


def free_osc(d, t0):
    t, ps, v = d["t"], d["pm"], d["valid"]
    m = (t > t0 + 0.3) & v
    tt, pp = t[m], ps[m]
    pk = [i for i in range(1, len(pp) - 1) if pp[i] > pp[i - 1] and pp[i] >= pp[i + 1] and pp[i] > np.radians(1.0)]
    # keep one peak per cycle
    clean = []
    for i in pk:
        if not clean or tt[i] - tt[clean[-1]] > 0.3:
            clean.append(i)
        elif pp[i] > pp[clean[-1]]:
            clean[-1] = i
    res = {}
    fig, ax = _fig(2, 4.5)
    ax[0].plot(t, ps * DEG, lw=0.8, label="psi_m"); ax[0].set_ylabel("psi [deg]")
    ax[1].plot(t, d["th"] * DEG); ax[1].set_ylabel("theta [deg]")
    if len(clean) >= 3:
        tp, ap = tt[clean], pp[clean]
        Td = np.mean(np.diff(tp))
        wd = 2 * math.pi / Td
        slope = np.polyfit(tp, np.log(ap), 1)[0]          # = -zeta*wn
        sig = -slope
        wn = math.sqrt(wd**2 + sig**2)
        zeta = sig / wn
        delta = sig * Td
        res = {"peaks used": len(clean), "period T_d [s]": Td, "omega_n [rad/s]": wn,
               "log decrement delta": delta, "zeta": zeta,
               "decay ratio first/last": ap[0] / ap[-1]}
        for k, (ti, ai) in enumerate(zip(tp, ap)):
            res[f"peak {k + 1:2d}: t [s], psi [deg]"] = f"{ti - tp[0]:7.3f}   {ai * DEG:7.2f}"
        ax[0].plot(tp, ap * DEG, "o", ms=3, label="peaks")
        ax[0].legend(loc="upper right")
    else:
        res = {"error": "too few oscillation peaks (is the ball tracked?)"}
    return res, _done(fig, ax)


def coupling(d, t0, step, me, wn):
    t, ps, v = d["t"], d["pm"], d["valid"]
    m = (t > t0) & (t < t0 + 1.5) & v
    peak = np.max(np.abs(ps[m])) if m.any() else float("nan")
    exp_ = me * step / wn
    res = {"first swing measured [deg]": peak * DEG, "expected (e/a) dW / wn [deg]": exp_ * DEG}
    fig, ax = _fig(2, 4.2)
    ax[0].plot(t, ps * DEG); ax[0].set_ylabel("psi [deg]")
    ax[0].axhline(-exp_ * DEG, ls=":", color="gray"); ax[0].axhline(exp_ * DEG, ls=":", color="gray")
    ax[1].plot(t, d["w"], label="omega"); ax[1].plot(t, d["wr"], "--", label="omega_ref")
    ax[1].set_ylabel("[rad/s]"); ax[1].legend()
    return res, _done(fig, ax)


# ---------------------------------------------------------------- Part C
def speed_steps(d, t0, t1, step):
    t, w, wr = d["t"], d["w"], d["wr"]
    m = (t >= t0) & (t < t1)
    tt, ww = t[m] - t0, w[m]
    wss = ww[tt > (t1 - t0) - 0.4].mean()
    try:
        t10 = tt[np.where(ww >= 0.1 * step)[0][0]]; t90 = tt[np.where(ww >= 0.9 * step)[0][0]]
        t63 = tt[np.where(ww >= 0.632 * step)[0][0]]
    except IndexError:
        t10 = t90 = t63 = float("nan")
    res = {"rise time 10-90% [ms]": (t90 - t10) * 1000, "time constant (63%) [ms]": t63 * 1000,
           "overshoot [%]": max(0.0, (ww.max() - step) / step * 100),
           "steady-state error [rad/s]": step - wss,
           "max |duty|": np.abs(d["du"]).max()}
    fig, ax = _fig(2, 4.2)
    ax[0].plot(t, wr, "--", label="omega_ref"); ax[0].plot(t, w, label="omega")
    ax[0].set_ylabel("[rad/s]"); ax[0].legend()
    ax[1].plot(t, d["du"]); ax[1].set_ylabel("duty")
    return res, _done(fig, ax)


# ---------------------------------------------------------------- Part D/E
def closed_loop(d, t0, label):
    t = d["t"]
    psi = d["pm"]
    ts = settle(t, psi, t0)
    m = t >= t0
    res = {"settling time (2 deg band) [s]": ts,
           "peak |psi| [deg]": np.abs(psi[m]).max() * DEG,
           "IAE of psi [deg s]": np.trapezoid(np.abs(psi[m]) * DEG, t[m]),
           "final hoop angle [deg]": d["th"][-1] * DEG,
           "peak |omega| [rad/s]": np.abs(d["w"][m]).max(),
           "max |duty|": np.abs(d["du"][m]).max()}
    fig, ax = _fig(3, 5.4)
    ax[0].plot(t, psi * DEG, label="psi_m (camera)"); ax[0].plot(t, d["ph"] * DEG, lw=0.8, label="psi_hat (used)")
    ax[0].axhspan(-2, 2, color="green", alpha=0.08); ax[0].set_ylabel("psi [deg]"); ax[0].legend(loc="upper right")
    ax[1].plot(t, d["th"] * DEG); ax[1].set_ylabel("theta [deg]")
    ax[2].plot(t, d["w"], label="omega"); ax[2].plot(t, d["wr"], "--", lw=0.8, label="omega_ref")
    ax[2].set_ylabel("[rad/s]"); ax[2].legend(loc="upper right")
    for a in ax:
        a.axvline(t0, color="k", lw=0.6, ls=":")
    ax[0].set_title(label, fontsize=9)
    return res, _done(fig, ax)


def compare(runs, title):
    """runs: list of (label, d, t0). Overlay psi and theta."""
    fig, ax = _fig(2, 4.6)
    for lab, d, t0 in runs:
        t = d["t"] - t0
        ax[0].plot(t, d["pm"] * DEG, label=lab)
        ax[1].plot(t, d["th"] * DEG, label=lab)
    ax[0].set_ylabel("psi [deg]"); ax[1].set_ylabel("theta [deg]")
    ax[0].axhspan(-2, 2, color="green", alpha=0.08)
    ax[0].legend(loc="upper right", fontsize=7); ax[0].set_title(title, fontsize=9)
    fig = _done(fig, ax)
    ax[-1].set_xlabel("t - t0 [s]")
    return fig


def delay_sweep(points, label):
    """points: list of (L_total_ms, ts)."""
    fig, ax = plt.subplots(figsize=(6, 3))
    L = [p[0] for p in points]
    ts = [p[1] if math.isfinite(p[1]) else np.nan for p in points]
    ax.plot(L, ts, "o-")
    for Lx, tx in zip(L, ts):
        if not math.isfinite(tx):
            ax.annotate("unstable", (Lx, 0), fontsize=7, rotation=90)
    ax.set_xlabel("total camera delay [ms]"); ax.set_ylabel("settling time [s]"); ax.set_title(label, fontsize=9)
    fig.tight_layout()
    return {f"L = {l:.0f} ms: t_s [s]": t for l, t in zip(L, ts)}, fig


def compare_sweeps(runs):
    """runs: list of (label, points). Overlay delay sweeps."""
    fig, ax = plt.subplots(figsize=(6, 3))
    for lab, pts in runs:
        L = [p[0] for p in pts]
        ts = [p[1] if math.isfinite(p[1]) else np.nan for p in pts]
        ax.plot(L, ts, "o-", label=lab)
        for Lx, tx in zip(L, ts):
            if not math.isfinite(tx):
                ax.plot([Lx], [0.3], "x", color=ax.lines[-1].get_color())
    ax.set_xlabel("total camera delay [ms]"); ax.set_ylabel("settling time [s]")
    ax.legend(fontsize=7, loc="upper left"); ax.set_title("Delay sweep (x: not settled)", fontsize=9)
    fig.tight_layout()
    return fig
