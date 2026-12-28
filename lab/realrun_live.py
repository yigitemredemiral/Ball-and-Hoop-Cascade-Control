"""Runs the live trials page on the real setup, with the ball or without it.

python realrun_live.py ball|motor <copy of a session folder>
"""
import json
import sys
import time

from PySide6 import QtCore

import cascade_lab as C

part, folder = sys.argv[1], sys.argv[2]
SIM = "sim" in sys.argv
PI8 = dict(k=8, sm="off")
TRIALS = {"ball": [("kick", {}), ("kick", PI8), ("kick", dict(PI8, fps=2)), ("kick", dict(PI8, fps=3)), ("kick", dict(PI8, wf=5)),
                   ("kick", dict(PI8, wm=5)), ("rest", dict(PI8, ps=10)), ("rest", dict(PI8, L=.2))],
          "motor": [("speed", {}), ("speed", dict(wf=5)), ("speed", dict(ws=-6)), ("speed", dict(L=-.1))]}[part]


def say(*a): print(time.strftime("%H:%M:%S"), *a, flush=True)


def main(w):
    w.resume(folder); L = w.pages[9]
    w.connect_sim() if SIM else w.connect_real()
    yield 3.5
    for k, (_, x) in w.pages[0].rows.items(): say(k, "-", x.text())
    if not w.dev or not w.cam: return
    txt = lambda: w.pages[0].rows["ball"][1].text()
    if part == "ball":
        for _ in range(3):
            t = time.time()
            while txt() in ("measuring", "not checked") and time.time() - t < 10: yield .2
            say("ball -", txt(), "psi", w.psi, "fps", round(w.cam.fps))
            if txt().startswith("at rest"): break
            w.set_zero(); yield .5
        else: say("STOP: the ball is not ready"); return
    if part == "motor" and w.ball_inside(False): say("STOP: the ball is still in the hoop"); return
    w.show_page(9)
    for test, values in TRIALS:
        L.normal(); L.test.set(test)
        for a, v in values.items(): getattr(L, a).set(v)
        n = len(w.runs); yield .3
        if not L.btn.isEnabled(): say("button locked:", L.need.text()); continue
        L.btn.click(); yield .2
        while w.runner.busy(): yield .1
        if len(w.runs) == n: say("NO RUN:", test, values, L.msg.text()); yield 1.0; continue
        r = w.runs[-1]; say(r.name, "|", json.dumps(r.numbers, default=float, ensure_ascii=False), r.stopped); yield .4
    w.grab().save(folder + f"/screen_{part}.png")


app = C.app_(); win = C.Lab(); g = main(win); st = {"t": time.time() + .5, "in": False}


def step():
    if st["in"] or time.time() < st["t"]: return
    st["in"] = True
    try: st["t"] = time.time() + next(g)
    except StopIteration: tm.stop(); say("END"); win.stop(); win.close(); app.quit()
    except Exception:
        import traceback; traceback.print_exc(); win.stop(); win.close(); app.quit()
    finally: st["in"] = False


tm = QtCore.QTimer(win); tm.timeout.connect(step); tm.start(20)
win.showMaximized(); app.exec()
