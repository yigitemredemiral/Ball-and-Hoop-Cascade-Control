"""Goes through the sheet with the lab program itself and keeps the raw data (for the expected results in the report).

python realrun.py motor <folder>            Steps 1 and 2, without the ball
python realrun.py ball <folder> [passes]    Steps 3 to 6, ball on the rails; every pass repeats all tests once
python realrun.py design <folder> [passes]  the design page with the controllers in DESIGNS
Add "sim" at the end to try it on the simulated setup.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
from scipy.signal import find_peaks

part, out = sys.argv[1], Path(sys.argv[2]).resolve()
SIM = "sim" in sys.argv
ONLY = next((a[5:].split(",") for a in sys.argv if a.startswith("only=")), None)     # only=delay_80_150,free
passes = int(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3].isdigit() else 1
os.environ["CASCADELAB_DIR"] = str(out / "app")
out.mkdir(parents=True, exist_ok=True)

from PySide6 import QtCore

import cascade_lab as C
import model as M

# slave, kcf, kct, theta_m (0: predictor off)
DESIGNS = [("PI", .12, 12, 60), ("PI", .2, 10, 60), ("PI", .2, 12, 60), ("PI", .2, 14, 60), ("P", .24, 12, 60)]
VALS = out / "values.json"


def say(*a): print(time.strftime("%H:%M:%S"), *a, flush=True)


def save(tag, r):
    n = len(list(out.glob(f"{tag}__*.npz"))) + 1
    np.savez_compressed(out / f"{tag}__{n}.npz", t=r.t, th=r.th, w=r.w, wr=r.wr, u=r.u, tb=r.tb, pb=r.pb, dist=r.dist, stopped=r.stopped, sim=r.sim,
                        info=json.dumps(r.info), numbers=json.dumps(r.numbers, default=float))
    u = r.u[(r.t > .8) & (r.t < 1.9)]
    say(tag, n, {k: v if isinstance(v, str) else round(float(v), 3) for k, v in r.numbers.items() if k != "ok" and v is not None}, f"max|w| {np.abs(r.w).max():.1f}", f"duty std {u.std():.3f}" if len(u) else "", r.stopped)


def bump_numbers(r):
    t, w = r.t, r.w
    y1, y2 = M.mean(t, w, -.4, 0), M.mean(t, w, .8, 1.35)
    return (y2 - y1) / (M.U2 - M.U1), float(t[(t > 0) & (w >= y1 + .632 * (y2 - y1))][0])


def free_numbers(r):
    """two peaks, two periods apart, as in the sheet"""
    t, p = r.tb, r.pb
    pk, _ = find_peaks(p, distance=12, height=4); pk = pk[t[pk] > .05]
    i, j = pk[0], pk[2]; Td = (t[j] - t[i]) / 2; d = math.log(p[i] / p[j]) / 2; z = d / math.hypot(2 * math.pi, d)
    return 2 * math.pi / Td / math.sqrt(1 - z * z), z


def main(w):
    P = w.pages

    def do(tag, page, tries=3):
        """presses the run button of a page; again if no run was recorded"""
        if ONLY and tag not in ONLY: do.r = None; return
        for k in range(tries):
            n = len(w.runs); w.show_page(page); yield .3
            if not P[page].btn.isEnabled(): say("button locked:", P[page].need.text()); yield 2.0; continue
            P[page].btn.click(); yield .2
            while w.runner.busy(): yield .1
            if len(w.runs) > n:
                r = w.runs[-1]
                if r.stopped and not r.stopped.startswith("The ball swung"): say(tag, "again:", r.stopped); yield 1.5; continue
                save(tag, r); do.r = r; return
            say(tag, "no run:", P[page].msg.text()); yield 3.0
        do.r = None; say("GAVE UP", tag)

    if SIM: w.connect_sim()
    else: w.connect_real()
    yield 3.5
    for k, (d, x) in P[0].rows.items(): say(k, "-", x.text())
    if not w.dev: return
    say(f"camera {w.cam.fps:.0f} fps" if w.cam else "no camera")

    if part == "motor":
        w.check_dir(); yield 4.0; say("direction -", P[0].rows["dir"][1].text())
        a = []
        for _ in range(3):
            yield from do("bump", 1)
            if do.r: a.append(bump_numbers(do.r)); say("K, tau =", *(round(x, 3) for x in a[-1]))
        if not a: return
        K, tau = round(float(np.median([x[0] for x in a])), 1), round(float(np.median([x[1] for x in a])), 3)
        v = dict(K=K, tau=tau, kP=round(4 / K, 3), kI=round(tau / K / .05, 3)); VALS.write_text(json.dumps(v)); say(v)
        P[1].K.set(K); P[1].tau.set(tau); P[2].kP.set(v["kP"]); P[2].kI.set(v["kI"]); P[2].ti.set(tau)
        for _ in range(3):
            for k in ("off", "P", "PI"):
                P[2].kind.set(k); w.values_changed(); yield from do("slave_" + k, 2); yield .8
        return

    v = json.loads(VALS.read_text())
    P[1].K.set(v["K"]); P[1].tau.set(v["tau"]); P[2].kP.set(v["kP"]); P[2].kI.set(v["kI"]); P[2].ti.set(v["tau"]); w.values_changed()
    if P[0].rows["ball"][1].text() != "at rest, set to 0\u00b0": w.set_zero(); yield 2.0; say("ball -", P[0].rows["ball"][1].text())
    if "wn" not in v:
        a = []
        for _ in range(3):
            yield from do("free", 3)
            if do.r:
                try: a.append(free_numbers(do.r)); say("wn, zeta =", *(round(x, 3) for x in a[-1]))
                except (IndexError, ValueError) as e: say("free swing could not be read", e)
        if not a: return
        v["wn"], v["z"] = round(float(np.median([x[0] for x in a])), 2), round(float(np.median([x[1] for x in a])), 3); VALS.write_text(json.dumps(v)); say(v)
    P[3].wn.set(v["wn"]); P[3].z.set(v["z"]); w.values_changed()
    for n in range(passes):
        say("pass", n + 1)
        if part == "design":
            D7 = P[7]
            for sl, kc, k, th in DESIGNS:
                D7.sl.set(sl); D7.kc.set(kc); D7.ti.set(v["tau"]); D7.k.set(k); D7.sm.set("on" if th else "off"); D7.th.set(th or 30); w.values_changed()
                yield from do(f"design_{sl}_{kc:g}_{k:g}_{th}", 7)
            continue
        for s, k in (("PI", 0), ("off", 8), ("PI", 8), ("PI", 4), ("PI", 12), ("PI", 20)):
            P[4].sl.set(s); P[4].k.set(k); w.values_changed(); yield from do(f"master_{s}_{k}", 4)
        for s in ("off", "PI"):
            P[5].sl.set(s); P[5].k.set(8); w.values_changed(); yield from do(f"dist_{s}", 5)
        P[6].sl.set("PI"); P[6].k.set(8)
        for d, th in ((80, 0), (80, 140)):
            P[6].d.set(d); P[6].sm.set("on" if th else "off"); P[6].th.set(th or 140); w.values_changed(); yield from do(f"delay_{d}_{th}", 6)


app = C.app_(); win = C.Lab(); g = main(win); st = {"t": time.time() + .5, "in": False}


def step():
    if st["in"] or time.time() < st["t"]: return
    st["in"] = True
    try: st["t"] = time.time() + next(g)
    except StopIteration: tm.stop(); say("END"); win.close(); app.quit()
    except Exception:
        import traceback; traceback.print_exc(); win.stop(); win.close(); app.quit()
    finally: st["in"] = False


tm = QtCore.QTimer(win); tm.timeout.connect(step); tm.start(20)
win.showMaximized(); app.exec()
