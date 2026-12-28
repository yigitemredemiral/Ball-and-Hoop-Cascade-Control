"""Goes through the whole experiment on the simulated setup and writes selftest.txt. With CASCADELAB_SHOTS set it also saves pictures.
CASCADELAB_PART=1, 2 or 3 runs one part, so that the parts can run at the same time."""
import os
import time
import traceback
from pathlib import Path

import numpy as np
from PySide6 import QtCore

import model as M


def attach(w, app):
    P, out = w.pages, []
    part = os.environ.get("CASCADELAB_PART", "")
    shots = os.environ.get("CASCADELAB_SHOTS")
    K, tau = 16.3, .115
    wn, z = 9.05, .032

    def check(name, ok, val=""):
        out.append(f"{'PASS' if ok else 'FAIL'}  {name}  {val}")

    def last(pg): return pg.runs()[-1].numbers

    def shot(name):
        if shots:
            app.processEvents(); Path(shots).mkdir(parents=True, exist_ok=True); w.grab().save(str(Path(shots) / f"{name}.png"))

    def test():
        shot("0_start"); check("run is blocked before connecting", not P[1].btn.isEnabled())
        w.connect_sim(); yield 3.0
        check("camera", w.cam.fps > 24, f"{w.cam.fps:.0f} fps"); check("ball at rest is 0 deg", w.psi is not None and abs(w.psi) < .02); shot("0_connect")
        if part in ("2", "3"):
            P[1].K.set(K); P[1].tau.set(tau); P[2].kP.set(.245); P[2].kI.set(.14); P[2].ti.set(.115); P[3].wn.set(wn); P[3].z.set(z)
        else: yield from first()
        if part in ("", "2"): yield from second()
        if part in ("", "3"): yield from live()
        w.show_page(8); w.pages[0].names.setText("Test"); yield .1; f = w.make_zip(); import zipfile; q = zipfile.ZipFile(f).namelist(); n = len({r.step for r in w.runs if r.step < 8}) + (4 in {r.step for r in w.runs} and w.pages[4].locus_data() is not None)
        check("ZIP with separate figures", all(sum(x.endswith(e) for x in q) == n for e in (".pdf", ".svg")) and sum(x.endswith(".csv") for x in q) == len(w.runs) and "results.txt" in q, f"{n} figures, {f.stat().st_size//1024} kB"); shot("8_results")
        n = len(list(w.folder.glob("*.csv"))); check("every run is saved", n == len(w.runs), str(n))

    def first():
        w.show_page(1); P[1].btn.click(); yield "run"
        P[1].K.set(K); P[1].tau.set(tau); yield .2; shot("1_motor"); check("motor model", last(P[1])["fit"] > 90, f"{last(P[1])['fit']:.0f} %")
        P[1].K.e.setText("abc"); check("wrong entry is refused", P[1].K.value() is None); P[1].K.e.setText("16,3"); check("decimal comma", P[1].K.value() == 16.3)
        w.show_page(2)
        for k in ("off", "P", "PI"):
            P[2].kind.set(k)
            if k == "P": check("P needs its gain", not P[2].btn.isEnabled()); P[2].kP.set(.245)
            if k == "PI": P[2].kI.set(.14); P[2].ti.set(.115)
            P[2].btn.click(); yield "run"
        a, b, c = (r.numbers for r in P[2].runs())
        check("P slave is faster than no slave", b["t63"] < .6 * a["t63"], f"{a['t63']:.3f} {b['t63']:.3f}"); check("PI slave has no offset", abs(c["steady"] - 4) < .1 and abs(c["after"] - 4) < .15, f"{c['steady']:.2f} {c['after']:.2f}")
        check("disturbance moves the uncontrolled motor", a["after"] < 2.4, f"{a['after']:.2f}"); yield .2; shot("2_slave")
        T = P[2].table; T.item(2, 0).setCheckState(QtCore.Qt.Unchecked); check("unticked run is hidden", len([1 for q, i in P[2].graph.items if hasattr(i, "getData")]) == 5)
        for i in range(2): T.item(i, 0).setCheckState(QtCore.Qt.Unchecked)
        check("all runs can be hidden", not P[2].graph.items); [T.item(i, 0).setCheckState(QtCore.Qt.Checked) for i in range(3)]
        T.selectRow(0); n = len(w.runs); P[2].rm.click(); check("delete button", len(w.runs) == n - 1 and T.rowCount() == 2 and [q.info["slave"] for q in P[2].runs()] == ["P", "PI"] and len(list((w.folder / "deleted").glob("*.csv"))) == 1); yield .2; shot("2_deleted")
        w.show_page(1); w.dev.simulated = False; n = len(w.runs); P[1].btn.click(); check("warning when the ball is inside", not w.runner.busy() and "Take it out" in P[1].msg.text()); shot("1_ball_inside")
        P[1].btn.click(); check("second press starts the test", w.runner.busy()); w.dev.simulated = True; yield "run"; P[1].delete(); yield .1; check("extra run is deleted", len(w.runs) == n)
        w.show_page(3); P[3].btn.click(); yield 1.0; check("run button is locked during a run", not P[3].btn.isEnabled()); yield "run"
        P[3].wn.set(wn); P[3].z.set(z); yield .2; shot("3_ball"); check("ball model", last(P[3])["fit"] > 85, f"{last(P[3])['fit']:.0f} %")

    def second():
        w.show_page(4)
        for s, k in (("PI", 0), ("off", 8), ("PI", 8), ("PI", 12)):
            P[4].sl.set(s); P[4].k.e.setText(str(k)); P[4].k.e.textEdited.emit(str(k)); P[4].btn.click(); yield "run"
            if s == "PI" and k == 8: shot("4_master_two")
        r = [x.numbers["ts"] for x in P[4].runs()]; check("cascade settles faster", isinstance(r[0], str) and (isinstance(r[1], str) or r[2] < .85 * r[1]), str(r)); check("gain follows to the next pages", P[6].k.value() == 12); yield .2; shot("4_master")
        P[4].k.set(8); P[4].k.e.textEdited.emit("8"); P[4].view.set("rl"); yield .2; shot("4_rootlocus")
        n = len(P[4].rl.items); P[4].table.item(1, 0).setCheckState(QtCore.Qt.Unchecked); check("root locus follows the ticks", len(P[4].rl.items) < n); yield .2; shot("4_rootlocus_unticked"); P[4].table.item(1, 0).setCheckState(QtCore.Qt.Checked)
        import cascade_lab as C; v = C.Lab(); v.resume(w.folder); check("session can be reopened", [(x.name, x.numbers["ts"]) for x in v.pages[4].runs()] == [(x.name, x.numbers["ts"]) for x in P[4].runs()], str([x.numbers["ts"] for x in v.pages[4].runs()])); v.timer.stop(); v.deleteLater()
        w.show_page(5)
        for s in ("off", "PI"): P[5].sl.set(s); P[5].btn.click(); yield "run"
        a, b = (x.numbers for x in P[5].runs()); check("slave removes the disturbance", b["hoop"] < .3 * a["hoop"], f"{a['hoop']:.0f} {b['hoop']:.0f} deg"); yield .2; shot("5_disturbance")
        w.show_page(6)
        for d, s in ((0, 0), (80, 0), (80, 140)):
            P[6].d.set(d); P[6].sm.set("on" if s else "off"); P[6].th.set(s or 140); P[6].btn.click(); yield "run"
        a, b, c = (x.numbers for x in P[6].runs()); check("delay spoils the loop", isinstance(b["ts"], str), str(b["ts"])); check("Smith predictor repairs it", not isinstance(c["ts"], str) and c["ts"] < 2.6, str(c["ts"])); yield .2; shot("6_delay")
        w.show_page(7); D = P[7]
        for sl, kc, k, th in (("PI", .14, 8, 0), ("PI", .235, 12, 60)):
            D.sl.set(sl); D.kc.set(kc); D.ti.set(tau); D.k.set(k); D.sm.set("on" if th else "off"); D.th.set(th or 30); w.values_changed(); D.btn.click(); yield "run"; yield .2; shot(f"7_design_{k}")
        a, b = (x.numbers for x in D.runs()); check("first design misses a goal", a["goals"] != "3 of 3", str(a)); check("good design reaches all goals", b["goals"] == "3 of 3", str(b))
        w.show_page(6); P[6].btn.click(); yield 1.5; w.stop(); yield .3; check("stop button", not w.runner.busy() and w.last[8] == 0)

    def live():
        L = P[9]
        if not P[7].runs():
            D = P[7]; w.show_page(7); D.sl.set("PI"); D.kc.set(.235); D.ti.set(tau); D.k.set(12); D.sm.set("on"); D.th.set(60); w.values_changed(); D.btn.click(); yield "run"
        w.show_page(9); L.normal(); yield .2; check("live page takes the design values", (L.kc.value(), L.k.value(), L.th.value(), L.sm.value()) == (.235, 12, 60, "on")); shot("9_live_start")

        def trial(test, **k):
            L.normal(); L.test.set(test)
            for a, v in k.items(): getattr(L, a).set(v)
            L.btn.click(); return "run"

        yield trial("speed", kc=.14, L=-.1); yield trial("speed", kc=.14, wf=5); a, b = L.runs()[-2:]
        check("speed step", abs(a.t[(a.t > 0) & (a.w > 2)][0]) < .1 and abs(M.mean(a.t, a.w, 1.5, 1.9) - 4) < .1, a.numbers["res"]); check("slow speed filter gives overshoot", b.w[b.t < 2].max() > a.w[a.t < 2].max() + .25, f"{a.w.max():.2f} {b.w.max():.2f}"); yield .2; shot("9_live_speed")
        yield trial("kick"); yield trial("kick", fps=3, sm="off", k=8); yield trial("kick", wm=5); a, b, c = L.runs()[-3:]; ts = lambda r: M.settle(r.tb[r.tb < 4], r.pb[r.tb < 4])
        check("live kick is like the design run", ts(a) is not None and ts(a) < 1.6, a.name + " " + a.numbers["res"]); check("fewer pictures are worse", ts(b) is None, b.name + " " + b.numbers["res"]); check("fewer pictures are really sent", np.median(np.diff(b.tb[b.tb > .1])) > 2.5 * np.median(np.diff(a.tb[a.tb > .1])))
        check("speed limit", c.numbers["peak"] < 5.6 < a.numbers["peak"], f"{a.numbers['peak']:.1f} {c.numbers['peak']:.1f}"); yield .2; shot("9_live_kick")
        L.ps.set(5); L.sm.set("on"); check("no set point with the predictor", not L.btn.isEnabled())
        yield trial("rest", ps=10, sm="off", k=8, ho="off"); r = L.runs()[-1]; true = M.mean(r.tb, r.pb, 3, 4)
        check("a constant set point does not hold the ball", abs(true) < 3, r.numbers["res"]); check("recorded angle has no jump at the set point", np.abs(np.diff(r.pb[(r.tb > -.5) & (r.tb < 1)])).max() < 4, f"{np.abs(np.diff(r.pb)).max():.1f}"); check("master follows the set point", M.mean(r.t, r.w, 3, 4) > .8, f"{M.mean(r.t, r.w, 3, 4):.2f} rad/s"); yield .2; shot("9_live_rest")
        w.show_page(5); P[5].btn.click(); yield "run"; check("other pages are back to normal", w.cam.ref == 0 and w.cam.skip == 1 and (not w.dev.simulated or (w.dev.c.p["wf"], w.dev.c.p["wmax"]) == (40, 10)))

    g = test(); st = {"until": time.time() + 1.0, "run": False, "t0": time.time()}

    def finish():
        t.stop(); out.append("ALL PASSED" if all(x.startswith("PASS") for x in out) else "THERE ARE FAILURES")
        Path(os.environ.get("CASCADELAB_DIR", ".")).mkdir(parents=True, exist_ok=True); (Path(os.environ.get("CASCADELAB_DIR", ".")) / "selftest.txt").write_text("\n".join(out), encoding="utf-8"); w.close(); app.quit()

    def step():
        if st.get("in"): return
        if st["run"]:
            if w.runner.busy():
                if time.time() - st["t0"] < 40: return
                out.append("FAIL  a run did not end"); finish(); return
        elif time.time() < st["until"]: return
        st["in"] = True
        try:
            x = next(g); st["run"] = x == "run"; st["t0"] = time.time(); st["until"] = time.time() + (0 if x == "run" else x)
        except StopIteration: finish()
        except Exception: out.append("FAIL  " + traceback.format_exc()); finish()
        finally: st["in"] = False

    t = QtCore.QTimer(w); t.timeout.connect(step); t.start(30)
