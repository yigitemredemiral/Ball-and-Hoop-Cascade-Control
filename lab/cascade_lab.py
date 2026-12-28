"""Cascade Lab: the program of the EE407 ball and hoop experiment.

python cascade_lab.py            opens the program
CascadeLab.exe --selftest        runs every test on the simulated setup and writes selftest.txt
"""
import csv
import ctypes
import json
import math
import os
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import Qt

import model as M
import ui
from link import MIN_FW, Board, SimBoard, find_port
from model import D
from plant import F_DIST, F_HB, F_MEAS, F_OVER, F_SENSOR
from ui import BALL_C, DIST_C, DUTY_C, HOOP_C, INK, RUNS, Diagram, Field, Graph, Segment, Video, card, label
from vision import CameraThread, RingTracker, SimCamera, find_ring, scan_cameras

SLAVE_NAME = {"off": "slave off", "P": "P slave", "PI": "PI slave"}
STEPS = ["Connect", "Motor", "Slave loop", "Ball", "Master loop", "Disturbance", "Time delay", "Your design", "Results", "Live trials"]
FAULTS = {F_MEAS: "The camera lost the ball, so the motor was stopped. Check the light and run again.",
          F_HB: "The computer was too busy and the motor was stopped. Run again.",
          F_SENSOR: "The encoder gave no signal or the wrong sign. Call the assistant.",
          F_OVER: "The hoop turned too fast and was stopped. Check your gains."}


def downloads_dir():
    return Path(os.environ.get("CASCADELAB_DIR") or Path.home() / "Documents" / "CascadeLab")


class Run:
    """one recorded test"""

    def __init__(self, step, name, info):
        self.step, self.name, self.info, self.rows, self.note = step, name, info, [], ""
        self.shown, self.color, self.numbers = True, RUNS[0], {}
        self.stopped, self.sim, self.id, self.ref_id = "", False, 0, None

    def finish(self, mark):
        a = np.array(self.rows, float)
        self.t = (a[:, 0] - mark) / 1000
        self.th, self.w, self.wr, self.u = a[:, 1] / 1000 * D, a[:, 2] / 1000, a[:, 3] / 1000, a[:, 4] / 1000
        self.psi, self.dist = a[:, 5] / 1000 * D, (a[:, 9].astype(int) & F_DIST) > 0
        self.wr[a[:, 8] < 2] = np.nan
        # with a set point the camera sends psi - psi_set: add it again from that picture on
        if self.ref_id is not None: self.psi[((a[:, 10] - self.ref_id) % 65536 < 32768) & (a[:, 0] >= mark - 5)] += self.info["ref"]
        # the camera sends 30 angles per second: keep one point per picture
        self.pictures(np.diff(a[:, 10]) != 0)

    def pictures(self, new):
        i = np.r_[True, new]
        self.tb, self.pb = self.t[i], self.psi[i]
        # with added dead time the board reports each angle late: put it back to the moment of the picture
        d = self.info.get("delay", 0)
        if d: self.tb = np.where(self.tb > .9 * d, self.tb - d, self.tb)


class Runner(QtCore.QObject):
    """Plays a script on the board and records the telemetry."""
    done = QtCore.Signal(object)
    state = QtCore.Signal(str)

    def __init__(self, lab):
        super().__init__()
        self.lab, self.run, self.lock = lab, None, threading.Lock()

    def busy(self):
        return self.run is not None

    def start(self, run, script, ball):
        self.run, self.script, self.mark, self.ball = run, script, None, ball
        self.late = self.played = False
        self.t_phase = time.perf_counter()
        self.quiet, self.rec = [], False
        self.camera_normal()
        if ball:
            self.phase = "calm"
            for c in [*M.cmds({**M.BUILTIN, **M.REST, "kv": 8, "kth": 0, "xd": 0, "pred": 0, "wf": M.WF, "wmax": M.WMAX, "wref": 0}), "m 3"]:
                self.lab.send(c)
            self.state.emit("Waiting for the ball to come to rest")
        else:
            for c in M.cmds({"wf": M.WF, "wmax": M.WMAX}): self.lab.send(c)
            self.play()
            self.state.emit("Running")

    def camera_normal(self):
        """every picture is sent and the set point of the ball is 0; returns the first picture that had a set point"""
        c = self.lab.cam
        if not c: return None
        k = c.ref_id; c.ref, c.skip = 0.0, 1; c.ref_id = None
        return k

    def play(self):
        self.phase, self.rec = "play", True
        threading.Thread(target=self._play, args=(self.run, self.script), daemon=True).start()

    def _play(self, run, script):
        """sends the commands at their times; a thread of its own, because drawing the window can take 50 ms"""
        t = time.perf_counter()
        for i, (wait, cs) in enumerate(script):
            t += wait
            while (d := t - time.perf_counter()) > 0:
                if self.run is not run: return
                time.sleep(min(d, .01))
            with self.lock:
                if self.run is not run: return
                if i and self.mark is None and time.perf_counter() - t > .03: self.late = True
                for c in cs:
                    if c == "mark": self.mark = self.lab.board_tick()
                    elif c.startswith("ref "): self.lab.cam.ref = float(c[4:]) / D
                    elif c.startswith("skip "): self.lab.cam.skip = int(c[5:])
                    else: self.lab.send(c)
        self.played = True

    def stop(self, why):
        with self.lock:
            if not self.run: return
            r, self.run = self.run, None
            self.lab.send("x")
        r.stopped, r.ref_id = why, self.camera_normal()
        if self.mark is not None and len(r.rows) > 60 and r.rows[-1][0] - self.mark > 400:
            r.finish(self.mark); self.done.emit(r)
        else:
            self.state.emit(why)

    def rows(self, rows):
        if not self.run: return
        for r in rows:
            for f, txt in FAULTS.items():
                if r[9] & f and r[8] == 0 and time.perf_counter() - self.t_phase > .4:
                    self.stop(txt); return
            if self.rec: self.run.rows.append(r)
        if self.ball and self.phase == "play" and self.lab.psi is not None and abs(self.lab.psi) > 1.3:
            self.stop("The ball swung past 75 degrees, so the run was stopped.")

    def tick(self):
        if not self.run: return
        now = time.perf_counter()
        if self.phase == "calm":
            p = self.lab.psi
            self.quiet.append((now, p))
            self.quiet = [q for q in self.quiet if now - q[0] < .6]
            v = [q[1] for q in self.quiet if q[1] is not None]
            still = len(v) > 10 and np.ptp(v) < 1.2 / D and abs(np.mean(v)) < 6 / D and now - self.t_phase > .8
            if now - self.t_phase > 12:
                self.stop("The ball did not come to rest. Is it on the rails and does the camera see it?"); return
            if still:
                for c in [*M.cmds({**M.BUILTIN, "wref": 0}), "m 2"]: self.lab.send(c)
                self.play()
                self.state.emit("Running")
            return
        if self.late:
            self.stop("The computer was too busy and the kick was not the same as before. Run again."); return
        if self.played:
            self.lab.send("x")
            r, self.run = self.run, None; r.ref_id = self.camera_normal()
            r.finish(self.align(r)); self.done.emit(r)

    def align(self, r):
        """The commands reach the board a few ms after they are sent: find the real step in the telemetry."""
        a = np.array(r.rows, float)
        if not len(a) or self.mark is None: return self.mark or 0
        test = r.info.get("test")
        if test == "rest" and not r.info["L"]: return self.mark            # only the camera thread changes something
        k = 3 if test == "speed" else {1: 4, 2: 3, 3: 3}.get(r.step, 8)
        m = np.flatnonzero((a[:, 0] >= self.mark - 60) & (a[:, 0] <= self.mark + 150))
        if len(m) < 3: return self.mark
        if r.step == 5 or test == "rest": k, x = 9, (a[m, 9].astype(int) & F_DIST) > 0
        else: x = a[m, k]
        j = np.flatnonzero(np.abs(np.diff(x.astype(float))) > (0.5 if k in (8, 9) else 20))
        return a[m[j[0] + 1], 0] - 5 if len(j) else self.mark


# ------------------------------------------------------------------------------------------- pages
class Page(QtWidgets.QWidget):
    """Common frame: title, diagram, controls on the left, graphs and the list of runs on the right."""
    focus = {"slave", "master"}
    wide = False

    def __init__(self, lab, n, title, lead):
        super().__init__(objectName="page")
        self.lab, self.n = lab, n
        self.v = QtWidgets.QVBoxLayout(self)
        self.v.setContentsMargins(22, 12, 22, 14); self.v.setSpacing(10)
        h = QtWidgets.QHBoxLayout(); h.setSpacing(18); h.addWidget(label(title, "title", False)); h.addWidget(label(lead, "lead"), 1); self.v.addLayout(h)

    def build(self, axes, cols, live=False):
        f, v = card(6); self.dia = Diagram(); v.addWidget(self.dia); self.v.addWidget(f)
        h = QtWidgets.QHBoxLayout(); h.setSpacing(12); self.v.addLayout(h, 1)
        sc = QtWidgets.QScrollArea(); sc.setWidgetResizable(True); sc.setFixedWidth(306); sc.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        f, self.left = card(); sc.setWidget(f); h.addWidget(sc)
        r = QtWidgets.QVBoxLayout(); r.setSpacing(12); h.addLayout(r, 1)
        f, v = card(12, 6); self.head = QtWidgets.QHBoxLayout(); v.addLayout(self.head)
        self.graph = Graph(axes); v.addWidget(self.graph, 1); r.addWidget(f, 1); self.gcard = v
        f, v = card(6, 0); self.table = QtWidgets.QTableWidget(0, len(cols) + 1); self.cols = cols
        t = self.table; t.setHorizontalHeaderLabels(["Run", *[c[0] for c in cols]]); t.verticalHeader().hide(); t.setShowGrid(False)
        t.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers); t.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        t.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection); t.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        hh = t.horizontalHeader(); hh.setDefaultAlignment(Qt.AlignLeft | Qt.AlignVCenter); hh.setSectionResizeMode(0, QtWidgets.QHeaderView.Stretch)
        for i in range(len(cols)): hh.setSectionResizeMode(i + 1, QtWidgets.QHeaderView.ResizeToContents)
        t.verticalHeader().setDefaultSectionSize(25); t.setFixedHeight(25 * 4 + 32); t.itemChanged.connect(self._tick); t.itemSelectionChanged.connect(self.draw)
        v.addWidget(t); self.low = QtWidgets.QHBoxLayout(); self.low.setSpacing(10); self.low.addWidget(f, 1); r.addLayout(self.low)
        self.tip = label("Untick a run to hide it. Click a run to read it with the cursors.", "hint", False); self.head.addWidget(self.tip); self.head.addStretch()
        self.rm = QtWidgets.QPushButton("Delete the selected run"); self.rm.setEnabled(False); self.rm.clicked.connect(self.delete); self.head.addWidget(self.rm)

    def run_button(self, text):
        self.btn = QtWidgets.QPushButton(text, objectName="run"); self.btn.clicked.connect(self.go)
        self.msg = label("", "hint"); self.left.addWidget(self.btn); self.left.addWidget(self.msg)

    def say(self, t, kind="hint"):
        self.msg.setObjectName(kind); self.msg.style().unpolish(self.msg); self.msg.style().polish(self.msg); self.msg.setText(t)

    # to be written by each page
    def ready(self): return ""
    def go(self): ...
    def numbers(self, run): return {}
    def plot(self, runs, main): ...
    def refresh(self): ...

    def runs(self): return [r for r in self.lab.runs if r.step == self.n]

    def _tick(self, it):
        if it.column() == 0:
            r = self.runs()
            if it.row() < len(r) and r[it.row()].shown != (it.checkState() == Qt.Checked):
                r[it.row()].shown = it.checkState() == Qt.Checked; self.draw()

    def selected(self):
        r = self.runs(); k = self.table.currentRow()
        return r[k] if 0 <= k < len(r) else (r[-1] if r else None)

    def added(self, run):
        used = [r.color for r in self.runs() if r.shown and r is not run]
        run.color = next((c for c in RUNS if c not in used), RUNS[len(self.runs()) % len(RUNS)])
        run.numbers = self.numbers(run)
        self.fill(len(self.runs()) - 1)
        self.say(run.stopped or "Done.", "warn" if run.stopped else "good")

    def delete(self):
        r = self.selected()
        if r is None or self.lab.runner.busy(): return
        k = self.runs().index(r); self.lab.delete_run(r); self.fill(min(k, len(self.runs()) - 1)); self.say(f"Run {r.id} is deleted.")

    def fill(self, row):
        """writes the list of runs and selects one row"""
        t = self.table; t.blockSignals(True); t.setRowCount(len(self.runs()))
        for i, r in enumerate(self.runs()):
            px = QtGui.QPixmap(14, 14); px.fill(QtGui.QColor(r.color))
            it = QtWidgets.QTableWidgetItem(QtGui.QIcon(px), f"{r.id}  {r.name}"); it.setFlags(Qt.ItemIsEnabled | Qt.ItemIsSelectable | Qt.ItemIsUserCheckable)
            it.setToolTip(r.name); it.setCheckState(Qt.Checked if r.shown else Qt.Unchecked); t.setItem(i, 0, it)
            for j, (_, key, fmt) in enumerate(self.cols):
                x = r.numbers.get(key); t.setItem(i, j + 1, QtWidgets.QTableWidgetItem("" if x is None else x if isinstance(x, str) else fmt.format(x)))
        if row >= 0: t.selectRow(row); t.scrollToItem(t.item(row, 0))
        t.blockSignals(False); self.draw()

    def draw(self):
        rs = [r for r in self.runs() if r.shown]
        main = self.selected()
        if main not in rs: main = rs[-1] if rs else None
        self.graph.clear()
        if main: self.plot(rs, main)

    def update_ready(self):
        self.refresh()
        why = "Connect to the setup first." if not self.lab.dev else self.ready()
        self.btn.setEnabled(not why and not self.lab.runner.busy()); self.rm.setEnabled(bool(self.runs()) and not self.lab.runner.busy())
        if not self.lab.runner.busy(): self.btn.setToolTip(why)
        self.need.setText(why); self.need.setVisible(bool(why))

    def finish_left(self):
        self.need = label("", "hint"); self.left.insertWidget(self.left.indexOf(self.btn), self.need); self.left.addStretch()


class Connect(QtWidgets.QWidget):
    def __init__(self, lab):
        super().__init__(objectName="page"); self.lab, self.n = lab, 0
        v = QtWidgets.QVBoxLayout(self); v.setContentsMargins(26, 18, 26, 18); v.setSpacing(12)
        v.addWidget(label("Connect", "title"))
        v.addWidget(label("Plug in the 12 V adapter, the USB cable of the board and the USB cable of the camera. Put the ball on the rails at the bottom of the hoop.", "lead"))
        h = QtWidgets.QHBoxLayout(); h.setSpacing(12); v.addLayout(h, 1)
        f, l = card(20, 12); f.setFixedWidth(430); h.addWidget(f)
        self.b = QtWidgets.QPushButton("Connect to the setup", objectName="run"); self.b.clicked.connect(lab.connect_real); l.addWidget(self.b)
        self.s = QtWidgets.QPushButton("No setup here? Use the simulated one", objectName="link"); self.s.clicked.connect(lab.connect_sim); l.addWidget(self.s)
        self.rows = {}
        for k, t in (("board", "Control board"), ("camera", "Camera"), ("fps", "Camera speed"), ("ball", "Ball"), ("dir", "Motor direction")):
            w = QtWidgets.QHBoxLayout(); d = label("\u25CB", wrap=False); d.setFixedWidth(20); n = label(f"<b>{t}</b>", wrap=False); n.setFixedWidth(120); x = label("not checked", "num")
            w.addWidget(d); w.addWidget(n); w.addWidget(x, 1); l.addLayout(w); self.rows[k] = (d, x)
        self.zero = QtWidgets.QPushButton("Find the ring and set the ball to 0\u00b0"); self.zero.clicked.connect(lab.set_zero); l.addWidget(self.zero)
        self.dir = QtWidgets.QPushButton("Check the motor direction (the hoop moves a little)"); self.dir.clicked.connect(lab.check_dir); l.addWidget(self.dir)
        l.addStretch()
        l.addWidget(label("Your names, printed on the results", "num")); self.names = QtWidgets.QLineEdit(); l.addWidget(self.names)
        l.addWidget(label("The red button or the <b>Esc</b> key stops the motor at any time. Keep hands, hair and cables away from the hoop while a test runs.", "hint"))
        f, r = card(); h.addWidget(f, 1); self.video = Video(420); r.addWidget(self.video, 1)
        r.addWidget(label("The dashed circle must pass through the centre of the ball. If it does not, press <i>Find the ring</i> again with the ball at rest.", "hint"))

    def mark(self, k, ok, text):
        d, x = self.rows[k]
        d.setText("\u25CF" if ok is not None else "\u25CB"); d.setStyleSheet(f"color:{ui.OK_C if ok else ui.DIST_C if ok is not None else ui.FAINT}; font-size:16px;"); x.setText(text)

    def update_ready(self):
        on = bool(self.lab.dev); self.zero.setEnabled(on and bool(self.lab.cam) and not self.lab.runner.busy()); self.dir.setEnabled(on and not self.lab.runner.busy())

    def draw(self): ...


class Motor(Page):
    def __init__(self, lab):
        super().__init__(lab, 1, "Motor", "A bump test on the open-loop actuator G<sub>v</sub>. Read the step from the graph and find the gain and the time constant.")
        self.build([("hoop speed \u03c9", "rad/s", 3), ("duty u", "", 1)], [("Fit of your model", "fit", "{:.0f} %")])
        self.dia.config(focus={"motor"}, slave="open"); l = self.left
        l.addWidget(label("Bump test", "h")); l.addWidget(label(f"<b>Take the ball out.</b> The duty of the motor goes from {M.U1:.2f} to {M.U2:.2f} at t = 0.", "hint"))
        self.run_button("Run the bump test")
        l.addSpacing(6); l.addWidget(label("Your model", "h"))
        l.addWidget(label("Drag the two cursors on the graph and calculate K and \u03c4. The dashed line is your model.", "hint"))
        self.K, self.tau = Field("K", "rad/s per duty", 5, 40), Field("\u03c4", "s", .02, .5)
        for w in (self.K, self.tau): l.addWidget(w); w.changed.connect(self.edited)
        self.finish_left()

    def go(self): self.lab.start(Run(1, "bump test", {}), M.script_bump(), False)

    def edited(self):
        for r in self.runs(): r.numbers = self.numbers(r)
        for i, r in enumerate(self.runs()):
            x = r.numbers.get("fit"); self.table.setItem(i, 1, QtWidgets.QTableWidgetItem("" if x is None else f"{x:.0f} %"))
        self.draw(); self.lab.values_changed()

    def fit(self, r):
        K, tau = self.K.value(), self.tau.value()
        if not (K and tau): return None
        m = r.t < 1.38; t, w = r.t[m], r.w[m]
        y = M.first_order(t, M.mean(t, w, -.4, 0), K * (M.U2 - M.U1), tau); k = t > -.4
        return t, y, M.fit_percent(w[k], y[k])

    def numbers(self, r):
        f = self.fit(r); return {} if f is None else {"fit": f[2]}

    def plot(self, rs, main):
        g = self.graph; k = main.t < 1.38
        for r in rs:
            m = r.t < 1.38; g.add(0, r.t[m], r.w[m], r.color); g.add(1, r.t[m], r.u[m], r.color)
        f = self.fit(main)
        if f: g.add(0, f[0], f[1], INK, 2, True)
        g.x(-.5, 1.35); g.y(0, 0, 10); g.y(1, 0, .6); g.follow(main.t[k], main.w[k], (-.1, 1.2))


class Slave(Page):
    def __init__(self, lab):
        super().__init__(lab, 2, "Slave loop", "The inner loop controls the hoop speed. Compare no feedback, a P controller and a PI controller.")
        self.build([("hoop speed \u03c9", "rad/s", 3), ("duty u", "", 1)], [("\u03c9 at 1.9 s", "steady", "{:.2f} rad/s"), ("t at 63 %", "t63", "{:.3f} s"), ("\u03c9 with L", "after", "{:.2f} rad/s")])
        l = self.left; l.addWidget(label("Controller G<sub>cf</sub>", "h"))
        self.kind = Segment([("off", "Off"), ("P", "P"), ("PI", "PI")]); l.addWidget(self.kind)
        self.note = label("", "hint"); l.addWidget(self.note)
        self.kP, self.kI, self.ti = Field("k<sub>cf</sub>", "duty per rad/s", .005, .6), Field("k<sub>cf</sub>", "duty per rad/s", .005, .4), Field("\u03c4<sub>I</sub>", "s", .02, 2)
        for w in (self.kP, self.kI, self.ti): l.addWidget(w); w.changed.connect(self.lab.values_changed)
        self.kind.changed.connect(self.lab.values_changed)
        l.addWidget(label(f"<b>Take the ball out.</b> The set point goes to {M.W_SET:.0f} rad/s at t = 0. From t = {M.T_L:.0f} s, L = \u2212{abs(M.L_SLAVE):.2f} is added to the duty, as if the supply voltage dropped.", "hint"))
        self.run_button("Run the step test"); self.finish_left()

    def ready(self):
        k = self.kind.value()
        if self.lab.pages[1].K.value() is None: return "Enter K on the Motor page first."
        if k == "P" and self.kP.value() is None: return "Enter k<sub>cf</sub>."
        if k == "PI" and None in (self.kI.value(), self.ti.value()): return "Enter k<sub>cf</sub> and \u03c4<sub>I</sub>."
        return ""

    def refresh(self):
        k = self.kind.value(); self.kP.setVisible(k == "P"); self.kI.setVisible(k == "PI"); self.ti.setVisible(k == "PI")
        self.note.setText({"off": "No speed feedback. The set point is turned into a duty with u = \u03c9<sub>set</sub>/K.", "P": "u = k<sub>cf</sub>(\u03c9<sub>set</sub> \u2212 \u03c9)",
                           "PI": "G<sub>cf</sub> = k<sub>cf</sub>(1 + 1/(\u03c4<sub>I</sub>s)). This one is used later as the slave loop."}[k])
        self.dia.config(focus={"slave"}, slave=k, txt={"slave": {"off": "1/K", "P": "P controller", "PI": "PI controller"}[k]})

    def params(self, k):
        """firmware parameters and the transfer function data of the slave loop, from the numbers entered"""
        K = self.lab.pages[1].K.value()
        a = {"off": (0, 0), "P": (self.kP.value(), 0), "PI": (self.kI.value(), self.ti.value())}[k]
        return M.slave_params(k, K, *a), a

    def go(self):
        k = self.kind.value(); p, a = self.params(k)
        nm = SLAVE_NAME[k] + ("" if k == "off" else f", kcf = {a[0]:g}") + (f", \u03c4I = {a[1]:g} s" if k == "PI" else "")
        self.lab.start(Run(2, nm, dict(slave=k, kcf=a[0], tauI=a[1])), M.script_slave(p), False)

    def numbers(self, r): return M.slave_numbers(r.t, r.w)

    def plot(self, rs, main):
        g = self.graph; g.region(0, M.T_L, M.T_L + 2, "#C22F3D14"); g.region(1, M.T_L, M.T_L + 2, "#C22F3D14")
        g.add(0, [-.4, 0, 0, 3.95], [0, 0, M.W_SET, M.W_SET], INK, 1.4, True)
        for r in rs:
            m = r.t < 3.95; g.add(0, r.t[m], r.w[m], r.color); g.add(1, r.t[m], r.u[m], r.color)
        m = main.t < 3.95; g.x(-.3, 3.95); g.y(0, -.3, 6); g.y(1, -.05, 1); g.follow(main.t[m], main.w[m], (0, 1.9))


class BallPage(Page):
    def video(self):
        self.vid = Video(188); self.vid.setFixedSize(190, 142); self.low.addWidget(self.vid)


class Ball(BallPage):
    def __init__(self, lab):
        super().__init__(lab, 3, "Ball", "The hoop kicks the ball and then stands still. The free swing gives the natural frequency and the damping ratio of G<sub>p</sub>.")
        self.build([("ball angle \u03c8", "\u00b0", 1)], [("Fit of your model", "fit", "{:.0f} %")]); self.dia.config(focus={"ball"}, slave="PI", txt={"slave": ""})
        l = self.left; l.addWidget(label("Free swing", "h")); l.addWidget(label("<b>Put the ball back on the rails.</b> The motor kicks the ball and holds the hoop from t = 0.", "hint"))
        self.run_button("Run the free swing"); l.addSpacing(6); l.addWidget(label("Your model", "h"))
        l.addWidget(label("Put the cursors on two peaks, n periods apart. The dashed line is your model.", "hint"))
        self.wn, self.z = Field("\u03c9<sub>n</sub>", "rad/s", 3, 20), Field("\u03b6", "", .001, .5)
        for w in (self.wn, self.z): l.addWidget(w); w.changed.connect(self.edited)
        self.finish_left(); self.video()

    edited = Motor.edited

    def go(self): self.lab.start(Run(3, "free swing", {}), M.script_free(), True)

    def fit(self, r):
        a, b = self.wn.value(), self.z.value()
        return None if None in (a, b) else M.free_model(r.tb, r.pb, a, b)

    def numbers(self, r):
        f = self.fit(r); return {} if f is None else {"fit": f[1]}

    def plot(self, rs, main):
        g = self.graph
        for r in rs: g.add(0, r.tb, r.pb, r.color)
        f = self.fit(main)
        if f: m = (main.tb > .05) & (main.tb < 4); g.add(0, main.tb[m], f[0][m], INK, 2, True)
        g.x(-.6, 5.9); g.y(0, -45, 45); g.follow(main.tb, main.pb, (.27, 1.68))


class Master(BallPage):
    COLS = [("inside \u00b15\u00b0 after", "ts", "{:.1f} s"), ("last swing", "end", "{:.1f}\u00b0")]
    n_, title, lead = 4, "Master loop", "The outer loop keeps the ball at the bottom: \u03c9<sub>set</sub> = k<sub>ct</sub>(0 \u2212 \u03c8). Try it with and without the slave loop."
    btn_text = "Kick the ball and run"

    def __init__(self, lab):
        super().__init__(lab, self.n_, self.title, self.lead)
        self.build([("ball angle \u03c8", "\u00b0", 5), ("hoop speed \u03c9", "rad/s", 3)], self.COLS)
        l = self.left; l.addWidget(label("Master controller", "h"))
        self.k = Field("k<sub>ct</sub>", "rad/s per rad", 0, 30); l.addWidget(self.k); self.k.changed.connect(self.lab.values_changed)
        l.addWidget(label("Slave loop", "h")); self.sl = Segment([("off", "Off"), ("P", "P"), ("PI", "PI")], 2); l.addWidget(self.sl); self.sl.changed.connect(self.lab.values_changed)
        self.extra()
        self.run_button(self.btn_text); self.finish_left(); self.video()

    def extra(self):
        self.left.addWidget(label("The same kick is used in every run. The controller takes over at t = 0. With k<sub>ct</sub> = 0 the hoop is only held still.", "hint"))
        self.tip.hide(); self.view = Segment([("t", "Response"), ("rl", "Root locus")]); self.view.setFixedWidth(230); self.head.insertWidget(0, self.view); self.view.changed.connect(self.draw)
        self.rl = Graph([("Im s", "", 1)], cursors=False, xlabel="Re s"); self.rlbox = QtWidgets.QWidget(); h = QtWidgets.QHBoxLayout(self.rlbox); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(10); h.addWidget(self.rl, 5)
        self.full = Graph([("Im s", "", 1)], cursors=False, xlabel="Re s"); h.addWidget(self.full, 3); self.gcard.addWidget(self.rlbox, 1); self.rlbox.hide()

    def ready(self):
        if self.lab.pages[1].K.value() is None: return "Enter K on the Motor page first."
        s = self.lab.pages[2]; k = self.sl.value()
        if k != "off" and None in s.params(k)[1]: return f"Enter the gains of the {k} controller on the Slave loop page first."
        if self.k.value() is None: return "Enter k<sub>ct</sub>."
        return ""

    def refresh(self):
        k, s = self.k.value(), self.sl.value()
        self.dia.config(slave=s, txt={"master": "P controller" if k is None else f"kct = {k:g}", "slave": {"off": "1/K", "P": "P controller", "PI": "PI controller"}[s]})
        if self.n == 4 and self.view.value() == "rl" and self.lab.stack.currentWidget() is self: self.draw()     # slow, so only when it is seen

    def label_(self, r):
        return "controller off" if self.k.value() == 0 else f"kct {self.k.value():g}, {SLAVE_NAME[self.sl.value()]}"

    def info(self):
        p, a = self.lab.pages[2].params(self.sl.value())
        return p, dict(kct=self.k.value(), slave=self.sl.value(), kcf=a[0], tauI=a[1])

    def go(self):
        p, i = self.info(); self.lab.start(Run(self.n, self.label_(None), i), M.script_master(p, i["kct"]), True)

    def numbers(self, r):
        ts = M.settle(r.tb, r.pb); long = r.t[-1] > 4.4
        return {"ts": "unstable" if r.stopped.startswith("The ball swung") else "not in 5 s" if ts is None or not long else ts,
                "end": M.swing(r.tb, r.pb, r.tb[-1] - .8, r.tb[-1] + 1), "hoop": abs(r.th[-1] - r.th[np.argmin(abs(r.t))])}

    def plot(self, rs, main):
        g = self.graph; g.region(0, -5, 5, "#1D7F5C1A", True); m = 0
        for r in rs: g.add(0, r.tb, r.pb, r.color); g.add(1, r.t, r.w, r.color); m = max(m, np.abs(r.pb).max())
        g.x(-1.0, 4.9); g.y(0, -max(60, m), max(60, m)); g.y(1, -10, 10); g.follow(main.tb, main.pb, (0, 2))

    def draw(self):
        super().draw()
        if self.n != 4: return
        rl = self.view.value() == "rl"; self.graph.setVisible(not rl); self.rlbox.setVisible(rl)
        if rl: self.locus()

    def locus_data(self, preview=False):
        """poles of the ticked runs and the root locus of their slave loops; preview adds the values typed now"""
        P = self.lab.pages; K, tau, wn, z = P[1].K.value(), P[1].tau.value(), P[3].wn.value(), P[3].z.value()
        if None in (K, tau, wn, z): return None
        pts, txt, names, kinds = [], [], [], []
        def pole(k, a, kc, n, col, name):
            c = M.poles_at(M.slave_tf(k, K, tau, *a), wn, z, kc); c = c[c.imag > .1]
            if not len(c): return
            c = c[np.argmax(c.real)]; pts.append((c, n, col)); names.append(name); kinds.append((k, *a))
            txt.append(f"<span style='color:{col or INK}'><b>{n}</b> {name}: <b>{c.real:.2f} \u00b1 j{c.imag:.2f}</b>, \u03b6 = {-c.real / abs(c):.2f}</span>")
        at = lambda r: (r.info["slave"], (r.info["kcf"], r.info["tauI"]), r.info["kct"])
        for r in self.runs():
            if r.shown: pole(*at(r), str(r.id), r.color, r.name)
        k, a, kc = self.sl.value(), tuple(P[2].params(self.sl.value())[1]), self.k.value()
        if preview and None not in (*a, kc) and (k, a, kc) not in [at(r) for r in self.runs()]: pole(k, a, kc, "?", None, "your entry, not run yet")
        c = [q[0] for q in pts] or [-2 + 9j]; style, curves, left = {"off": Qt.DotLine, "P": Qt.DashLine, "PI": Qt.SolidLine}, [], -14
        for k, *a in dict.fromkeys(kinds):
            _, b, zz, pp = M.locus(M.slave_tf(k, K, tau, *a), wn, z); left = max(-55, min(left, 1.12 * pp.real.min())); curves.append((SLAVE_NAME[k], b, int(np.argmax(b[0].imag)), style[k], zz, pp))
        return dict(pts=pts, txt=txt, names=names, curves=curves, left=left, x=(min(-3.4, 1.25 * min(q.real for q in c)), .6), y=(min(8.0, min(q.imag for q in c) - 1), max(11.5, 1.2 + max(q.imag for q in c))))

    def locus(self):
        """one numbered disc per ticked run, in the colour of the run, on the root locus of its slave loop"""
        g, u = self.rl, self.full; g.clear(); u.clear(); q = self.locus_data(True)
        if q is None: g.read.setText("Enter K, \u03c4, \u03c9<sub>n</sub> and \u03b6 on the Motor and Ball pages first."); return
        pts, txt, left, x0, y0, y1 = q["pts"], q["txt"], q["left"], q["x"][0], *q["y"]
        if not pts: g.read.setText("Tick a run to see its ball poles."); return
        def mark(v, sym, brush, col=INK, size=11):
            it = ui.pg.ScatterPlotItem(np.real(v), np.imag(v), symbol=sym, size=size, brush=brush, pen=ui.pg.mkPen(col, width=1.6)); it.setZValue(5); u.p[0].addItem(it); u.items.append((u.p[0], it))
        u.add(0, [0, 0], [-60, 60], INK, 1); u.add(0, [-80, 20], [0, 0], INK, .8)
        for name, b, i, st, zz, pp in q["curves"]:
            for n in range(b.shape[1]): u.add(0, b[:, n].real, b[:, n].imag, "#8A94A3", 1.8).setPen(ui.pg.mkPen("#8A94A3", width=1.8, style=st))
            mark(pp, "x", INK); mark(zz, "o", "w"); x, y = b[:, i].real, b[:, i].imag
            g.add(0, x, y, "#8A94A3", 2).setPen(ui.pg.mkPen("#8A94A3", width=2, style=st))
            m = np.flatnonzero((x < .86 * x0) | (y > y1 - .5)); e = m[0] if len(m) else int(np.argmin(x))
            t = ui.pg.TextItem(name, color="#5B6675", anchor=(-.08, 1.05)); t.setPos(x[e], y[e]); g.p[0].addItem(t); g.items.append((g.p[0], t))
        for c, _, col in pts: mark([c, np.conj(c)], "s", col or "w", col or INK, 8)
        u.add(0, [x0, .6, .6, x0, x0], [y0, y0, y1, y1, y0], "#C22F3D", 2.2); u.x(left, 4); u.y(0, -20, 20)
        u.read.setText("<b>Whole root locus.</b> \u00d7 open-loop poles, \u25cb zeros. <span style='color:#C22F3D'>The red box</span> is the part on the left.")
        for c, n, col in pts:
            d = ui.pg.ScatterPlotItem([c.real], [c.imag], symbol="o", size=26, brush=col or "w", pen=ui.pg.mkPen(col or INK, width=2)); d.setZValue(5); g.p[0].addItem(d); g.items.append((g.p[0], d))
            t = ui.pg.TextItem(html=f"<b style='color:{'white' if col else INK}'>{n}</b>", anchor=(.5, .5)); t.setZValue(6); t.setPos(c.real, c.imag); g.p[0].addItem(t); g.items.append((g.p[0], t))
        g.add(0, [0, 0], [-60, 60], INK, 1.5); g.x(x0, .6); g.y(0, y0, y1)
        g.read.setText("Ball pole of every ticked run (upper one of the pair). <b>Further left: the swing dies out faster.</b> The camera delay is not in this model.<br>" + "<br>".join("&nbsp;&nbsp;&nbsp;".join(txt[i:i + 2]) for i in range(0, len(txt), 2)))


class Disturbance(Master):
    n_, title, lead = 5, "Disturbance", "The ball rests at the bottom. Then L acts on the motor. Which structure notices it first?"
    btn_text = "Apply the disturbance"
    COLS = [("largest \u03c8", "psi", "{:.1f}\u00b0"), ("hoop moved", "hoop", "{:.0f}\u00b0")]

    def __init__(self, lab):
        super().__init__(lab); self.graph.axes[0] = ("ball angle", "\u00b0", 1); self.graph.p[1].setLabel("left", "hoop angle (\u00b0)")

    def extra(self): self.left.addWidget(label(f"L = +{M.L_REST:.2f} is added to the duty for {M.L_DUR:.0f} s, starting at t = 0. The master loop stays on.", "hint"))
    def go(self):
        p, i = self.info(); self.lab.start(Run(5, self.label_(None), i), M.script_rest(p, i["kct"]), True)
    def draw(self): Page.draw(self)

    def numbers(self, r):
        m = r.tb > 0; k = r.t > 0; z = r.th[np.argmin(abs(r.t))]
        return {"psi": np.abs(r.pb[m]).max(), "hoop": np.abs(r.th[k] - z).max(), "w": np.abs(r.w[k]).max()}

    def plot(self, rs, main):
        g = self.graph; g.region(0, 0, M.L_DUR, "#C22F3D14"); g.region(1, 0, M.L_DUR, "#C22F3D14"); top = 40
        for r in rs: z = r.th[np.argmin(abs(r.t))]; g.add(0, r.tb, r.pb, r.color); g.add(1, r.t, r.th - z, r.color); top = max(top, np.abs(r.th - z).max())
        g.x(-.8, 3.9); g.y(0, -12, 12); g.y(1, -.15 * top, top); g.follow(main.tb, main.pb, (0, 1))


class Delay(Master):
    n_, title, lead = 6, "Time delay", "Extra dead time is put on the camera signal. See what it does to the master loop and what the Smith predictor can repair."

    def extra(self):
        l = self.left; l.addWidget(label("Time delay", "h")); self.d = Field("\u03b8<sub>add</sub>", "ms", 0, 200); self.d.set(0); l.addWidget(self.d); self.d.changed.connect(self.lab.values_changed)
        l.addWidget(label("Smith predictor", "h")); self.sm = Segment([("off", "Off"), ("on", "On")]); l.addWidget(self.sm); self.sm.changed.connect(self.lab.values_changed)
        self.th = Field("\u03b8<sub>m</sub>", "ms", 5, 350); l.addWidget(self.th); self.th.changed.connect(self.lab.values_changed)
        self.th.setToolTip("Dead time of the model in the predictor: the delay of the camera plus the delay you added")
        self.hint = label("\u03b8<sub>m</sub> is the dead time in the model. The camera itself needs about 60 ms.", "hint"); l.addWidget(self.hint)

    def ready(self):
        w = super().ready()
        if w: return w
        if self.d.value() is None: return "Enter the added delay (0 to 200 ms)."
        if self.sm.value() == "on":
            if self.th.value() is None: return "Enter \u03b8<sub>m</sub>."
            P = self.lab.pages[3]
            if None in (P.wn.value(), P.z.value()): return "The predictor needs your ball model. Enter \u03c9<sub>n</sub> and \u03b6 on the Ball page."
        return ""

    def refresh(self):
        super().refresh(); on = self.sm.value() == "on"; self.th.setVisible(on); self.hint.setVisible(on)
        self.dia.config(delay=(self.d.value() or 0) / 1000, smith=on)

    def draw(self): Page.draw(self)

    def go(self):
        p, i = self.info(); d, on = self.d.value() / 1000, self.sm.value() == "on"; th = self.th.value() / 1000 if on else None
        i.update(delay=d, smith=th); B = self.lab.pages[3]
        if on: p = {**p, "mc": B.wn.value() ** 2, "mb": 2 * B.z.value() * B.wn.value(), "me": M.KB}
        nm = f"kct {i['kct']:g}" + ("" if i["slave"] == "PI" else ", " + SLAVE_NAME[i["slave"]]) + f", +{d*1000:.0f} ms" + (f", Smith {th*1000:.0f}" if on else "")
        self.lab.start(Run(6, nm, i), M.script_master(p, i["kct"], d, th), True)


class Design(BallPage):
    """the group chooses every value; one run checks all goals"""
    def __init__(self, lab):
        super().__init__(lab, 7, "Your design", "Choose the whole controller yourself. One run kicks the ball and then disturbs the motor. Reach all three goals.")
        self.build([("ball angle \u03c8", "\u00b0", 5), ("hoop speed \u03c9", "rad/s", 3)],
                   [("inside \u00b15\u00b0 after", "ts", "{:.2f} s"), ("largest \u03c9", "peak", "{:.1f} rad/s"), ("hoop moved", "turn", "{:.0f}\u00b0"), ("goals", "goals", "{}")])
        l = self.left; G = M.GOALS; ch = lab.values_changed
        l.addWidget(label("Goals", "h")); self.goal = {}
        for k, t in (("ts", f"ball inside \u00b15\u00b0 within {G['ts']:g} s"), ("peak", f"hoop speed at most {G['peak']:g} rad/s"), ("turn", f"L turns the hoop at most {G['turn']:g}\u00b0")):
            w = QtWidgets.QHBoxLayout(); d = label("\u25CB", wrap=False); d.setFixedWidth(20); w.addWidget(d); w.addWidget(label(t, "num"), 1); l.addLayout(w); self.goal[k] = d
        l.addWidget(label("Slave controller", "h")); self.sl = Segment([("off", "Off"), ("P", "P"), ("PI", "PI")], 2); l.addWidget(self.sl); self.sl.changed.connect(ch)
        self.kc, self.ti = Field("k<sub>cf</sub>", "duty per rad/s", .005, .6), Field("\u03c4<sub>I</sub>", "s", .02, 2)
        self.k = Field("k<sub>ct</sub>", "rad/s per rad", 0, 30); self.sm = Segment([("off", "Off"), ("on", "On")]); self.th = Field("\u03b8<sub>m</sub>", "ms", 5, 350)
        for w in (self.kc, self.ti): l.addWidget(w); w.changed.connect(ch)
        l.addWidget(label("Master controller", "h")); l.addWidget(self.k); self.k.changed.connect(ch)
        l.addWidget(label("Smith predictor", "h")); l.addWidget(self.sm); self.sm.changed.connect(ch); l.addWidget(self.th); self.th.changed.connect(ch)
        self.run_button("Test the design"); self.finish_left(); self.video(); self.tip.setText("Dashed: the same kick with the controller off, if you made that run on the Master loop page.")

    def refresh(self):
        s, on = self.sl.value(), self.sm.value() == "on"; self.kc.setVisible(s != "off"); self.ti.setVisible(s == "PI"); self.th.setVisible(on)
        self.dia.config(slave=s, smith=on, txt={"master": "P controller" if self.k.value() is None else f"kct = {self.k.value():g}", "slave": {"off": "1/K", "P": "P controller", "PI": "PI controller"}[s]})

    def ready(self):
        P, s = self.lab.pages, self.sl.value()
        if P[1].K.value() is None: return "Enter K on the Motor page first."
        if s != "off" and self.kc.value() is None: return "Choose k<sub>cf</sub>."
        if s == "PI" and self.ti.value() is None: return "Choose \u03c4<sub>I</sub>."
        if self.k.value() is None: return "Choose k<sub>ct</sub>."
        if self.sm.value() == "on":
            if self.th.value() is None: return "Choose \u03b8<sub>m</sub>."
            if None in (P[3].wn.value(), P[3].z.value()): return "The predictor needs your ball model. Enter \u03c9<sub>n</sub> and \u03b6 on the Ball page."
        return ""

    def go(self):
        P, s, k = self.lab.pages, self.sl.value(), self.k.value(); kc, ti = (0 if s == "off" else self.kc.value()), (self.ti.value() if s == "PI" else 0)
        th = self.th.value() / 1000 if self.sm.value() == "on" else None; p = M.slave_params(s, P[1].K.value(), kc, ti)
        if th: p.update(mc=P[3].wn.value() ** 2, mb=2 * P[3].z.value() * P[3].wn.value(), me=M.KB)
        nm = f"{max([int(r.name.split(chr(58))[0]) for r in self.runs()], default=0) + 1}: " + ("slave off" if s == "off" else f"{s} {kc:g}" + (f", {ti:g} s" if s == "PI" else "")) + f", kct {k:g}" + (f", Smith {th * 1000:.0f}" if th else "")
        self.lab.start(Run(7, nm, dict(slave=s, kcf=kc, tauI=ti, kct=k, smith=th)), M.script_design(p, k, th), True)

    def draw(self):
        for d in self.goal.values(): d.setText("\u25CB"); d.setStyleSheet("")
        super().draw()

    def numbers(self, r):
        n = M.design_numbers(r.t, r.w, r.th, r.tb, r.pb); G = M.GOALS
        n["ok"] = {k: n[k] is not None and not r.stopped and n[k] <= G[k] for k in G}; n["goals"] = f"{sum(n['ok'].values())} of 3"
        if n["ts"] is None: n["ts"] = "unstable" if r.stopped.startswith("The ball swung") else f"not in {M.T_D:.0f} s"
        return n

    def plot(self, rs, main):
        g = self.graph; g.region(0, -5, 5, "#1D7F5C1A", True); m = 0
        for i in (0, 1): g.region(i, M.T_D, M.T_D + M.L_DUR, "#C22F3D14")
        ref = [r for r in self.lab.pages[4].runs() if r.info.get("kct") == 0]
        if ref: k = ref[-1].tb < M.T_D; g.add(0, ref[-1].tb[k], ref[-1].pb[k], ui.FAINT, 1.6, True)
        for r in rs: g.add(0, r.tb, r.pb, r.color); g.add(1, r.t, r.w, r.color); m = max(m, np.abs(r.pb).max())
        for y in (-M.GOALS["peak"], M.GOALS["peak"]): g.hline(1, y, DIST_C)
        g.x(-1.0, 6.5); g.y(0, -max(60, m), max(60, m)); g.y(1, -11, 11); g.follow(main.tb, main.pb, (0, M.GOALS["ts"]))
        for k, d in self.goal.items():
            ok = main.numbers["ok"][k]; d.setText("\u25CF"); d.setStyleSheet(f"color:{ui.OK_C if ok else DIST_C}; font-size:16px;")


class Results(QtWidgets.QWidget):
    def __init__(self, lab):
        super().__init__(objectName="page"); self.lab, self.n = lab, 8
        v = QtWidgets.QVBoxLayout(self); v.setContentsMargins(26, 18, 26, 18); v.setSpacing(12)
        v.addWidget(label("Results", "title")); v.addWidget(label("Every run is saved as soon as it ends. Save the ZIP at the end: it has every graph as a separate vector figure (PDF and SVG), the result tables and the data. Hidden runs are not drawn.", "lead"))
        f, l = card(); v.addWidget(f, 1); self.vals = label("", "num"); l.addWidget(self.vals)
        self.t = QtWidgets.QTableWidget(0, 4); self.t.setHorizontalHeaderLabels(["Run", "Test", "Settings", "Result"]); self.t.verticalHeader().hide(); self.t.setShowGrid(False)
        self.t.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers); self.t.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.t.horizontalHeader().setDefaultAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        for i, m in enumerate((QtWidgets.QHeaderView.ResizeToContents,) * 3 + (QtWidgets.QHeaderView.Stretch,)): self.t.horizontalHeader().setSectionResizeMode(i, m)
        l.addWidget(self.t, 1); h = QtWidgets.QHBoxLayout(); l.addLayout(h)
        self.b = QtWidgets.QPushButton("Save our results as a ZIP", objectName="run"); self.b.clicked.connect(self.save); h.addWidget(self.b)
        o = QtWidgets.QPushButton("Open the folder"); o.clicked.connect(lambda: (lab.folder.mkdir(parents=True, exist_ok=True), QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(lab.folder))))); h.addWidget(o)
        self.msg = label("", "good"); h.addWidget(self.msg, 1)

    def update_ready(self):
        P = self.lab.pages; n = lambda f, u="": "\u2013" if f.value() is None else f"{f.value():g}{u}"
        self.vals.setText(f"Your model: K = <b>{n(P[1].K)}</b>, \u03c4 = <b>{n(P[1].tau, ' s')}</b>, \u03c9<sub>n</sub> = <b>{n(P[3].wn, ' rad/s')}</b>, \u03b6 = <b>{n(P[3].z)}</b> "
                          f"&nbsp;&nbsp; P slave: k<sub>cf</sub> = <b>{n(P[2].kP)}</b> &nbsp;&nbsp; PI slave: k<sub>cf</sub> = <b>{n(P[2].kI)}</b>, \u03c4<sub>I</sub> = <b>{n(P[2].ti, ' s')}</b>")
        self.t.setRowCount(len(self.lab.runs)); self.b.setEnabled(bool(self.lab.runs) and not self.lab.runner.busy())
        for i, r in enumerate(self.lab.runs):
            for j, x in enumerate((str(r.id), STEPS[r.step], r.name, self.lab.result_text(r))): self.t.setItem(i, j, QtWidgets.QTableWidgetItem(x))

    def save(self):
        try:
            p = self.lab.make_zip(); self.msg.setText(f"Saved: {p.name}")
        except OSError: self.msg.setText("The ZIP is open in another program. Close it and try again.")

    def draw(self): ...


class Live(BallPage):
    """For the assistants: one test, any value changed. The other pages are not affected."""
    COLS = [("result", "res", "{}"), ("largest \u03c9", "peak", "{:.1f} rad/s"), ("hoop moved", "hoop", "{:.0f}\u00b0")]
    LEAD = {"speed": "Only the slave loop, ball out. The hoop goes to \u03c9<sub>set</sub> at t = 0, L acts from t = 2 s.",
            "kick": "The usual kick. The controller takes over at t = 0, L acts for 2 s from t = 4 s.",
            "rest": "The ball rests at the bottom. \u03c8<sub>set</sub> and L (for 2 s) start at t = 0."}

    def __init__(self, lab):
        super().__init__(lab, 9, "Live trials", "For the assistants. Change one value, guess the result, then run. The runs are drawn over each other.")
        self.build([("ball angle \u03c8", "\u00b0", 5), ("hoop speed \u03c9", "rad/s", 3)], self.COLS)
        self.filled = self.quiet = False
        head = lambda t: self.left.addWidget(label(t, "h"))

        def add(w):
            self.left.addWidget(w); w.changed.connect(lambda: self.quiet or lab.values_changed()); return w

        head("Test"); self.test = add(Segment([("speed", "Speed step"), ("kick", "Kick"), ("rest", "From rest")], 1))
        self.lead = label("", "hint"); self.left.addWidget(self.lead)
        head("Slave controller"); self.sl = add(Segment([("off", "Off"), ("P", "P"), ("PI", "PI")], 2))
        self.kc = add(Field("k<sub>cf</sub>", "duty per rad/s", .005, .6)); self.ti = add(Field("\u03c4<sub>I</sub>", "s", .02, 2))
        self.hm = label("Master controller", "h"); self.left.addWidget(self.hm)
        self.k = add(Field("k<sub>ct</sub>", "rad/s per rad", 0, 30)); self.sm = add(Segment([("off", "Smith off"), ("on", "Smith on")]))
        self.th = add(Field("\u03b8<sub>m</sub>", "ms", 5, 350)); self.d = add(Field("\u03b8<sub>add</sub>", "ms added", 0, 200))
        head("Reference and disturbance")
        self.ws = add(Field("\u03c9<sub>set</sub>", "rad/s", -9, 9)); self.ps = add(Field("\u03c8<sub>set</sub>", "\u00b0", -20, 20)); self.L = add(Field("L", "duty", -.3, .3))
        head("Filter and limits")
        self.wf = add(Field("f<sub>\u03c9</sub>", "Hz, speed filter", 2, 200)); self.wm = add(Field("\u03c9<sub>max</sub>", "rad/s, limit", 1, 13))
        self.hh = label("Pictures used per second", "h"); self.left.addWidget(self.hh); self.fps = add(Segment([(1, "30"), (2, "15"), (3, "10")]))
        self.ho = add(Segment([("on", "Quiet at the bottom"), ("off", "Always active")]))
        b = QtWidgets.QPushButton("Back to our final values"); b.clicked.connect(self.normal); self.left.addWidget(b)
        self.run_button("Run"); self.finish_left(); self.video(); self.normal()
        self.tip.hide(); self.btn.setFixedWidth(130)                       # the list of values is long: the run button stays above the graph
        for i, x in enumerate((self.btn, self.need, self.msg)): self.head.insertWidget(i, x, 0 if i == 0 else 1)

    def normal(self):
        """the values of the last run on the design page, or of the Slave loop page"""
        P = self.lab.pages; done = P[7].runs() if len(P) > 7 else []; i = done[-1].info if done else {}
        self.quiet = True; self.sl.set(i.get("slave", "PI")); s = P[2] if len(P) > 2 else None
        self.kc.set(i.get("kcf") or (s and s.kI.value())); self.ti.set(i.get("tauI") or (s and s.ti.value())); self.k.set(i.get("kct", 12))
        self.th.set(round((i.get("smith") or .06) * 1000)); self.sm.set("on" if not done or i.get("smith") else "off")
        self.d.set(0); self.ws.set(M.W_SET); self.ps.set(0); self.L.set(0); self.wf.set(M.WF); self.wm.set(M.WMAX); self.fps.set(1); self.ho.set("on")
        self.quiet = False; self.lab.values_changed()

    def fields(self):
        """the entries that belong to the chosen test"""
        t, s = self.test.value(), self.sl.value(); ball = t != "speed"
        return [(self.kc, s != "off"), (self.ti, s == "PI"), (self.k, ball), (self.th, ball and self.sm.value() == "on"), (self.d, ball), (self.ws, not ball), (self.ps, ball), (self.L, True), (self.wf, True), (self.wm, True)]

    def refresh(self):
        if not self.filled and self.lab.stack.currentIndex() == 9 and self.kc.value() is None and self.lab.pages[2].kI.value(): self.filled = True; self.normal()
        s, ball = self.sl.value(), self.test.value() != "speed"; self.lead.setText(self.LEAD[self.test.value()])
        for w, on in self.fields(): w.setVisible(on)
        for w in (self.hm, self.sm, self.hh, self.fps, self.ho): w.setVisible(ball)
        k = self.k.value()
        self.dia.config(slave=s, smith=ball and self.sm.value() == "on", delay=(self.d.value() or 0) / 1000 if ball else 0, focus={"slave", "master"} if ball else {"slave"},
                        txt={"master": "P controller" if k is None else f"kct = {k:g}", "slave": {"off": "1/K", "P": "P controller", "PI": "PI controller"}[s]})

    def ready(self):
        P = self.lab.pages
        if P[1].K.value() is None: return "Enter K on the Motor page first."
        if any(on and w.value() is None for w, on in self.fields()): return "An entry is empty or outside its limits."
        if self.test.value() != "speed" and self.sm.value() == "on":
            if None in (P[3].wn.value(), P[3].z.value()): return "The predictor needs your ball model. Enter \u03c9<sub>n</sub> and \u03b6 on the Ball page."
            if self.ps.value(): return "The predictor works only for \u03c8<sub>set</sub> = 0. Turn it off for this test."
        return ""

    def go(self):
        P, t, s = self.lab.pages, self.test.value(), self.sl.value(); ball = t != "speed"
        kc, ti = (0 if s == "off" else self.kc.value()), (self.ti.value() if s == "PI" else 0); p = M.slave_params(s, P[1].K.value(), kc, ti)
        o = dict(L=self.L.value(), wf=self.wf.value(), wmax=self.wm.value())
        new = []                                                           # what is unusual comes first in the name
        if ball:
            th = self.th.value() / 1000 if self.sm.value() == "on" else None
            o.update(kct=self.k.value(), delay=self.d.value() / 1000, smith=th, ref=self.ps.value(), skip=self.fps.value(), hold=self.ho.value() == "on")
            if th: p.update(mc=P[3].wn.value() ** 2, mb=2 * P[3].z.value() * P[3].wn.value(), me=M.KB)
            if o["ref"]: new.append(f"set {o['ref']:g}\u00b0")
            if o["skip"] > 1: new.append(f"{30 // o['skip']} fps")
            if o["delay"]: new.append(f"+{o['delay'] * 1000:.0f} ms")
            if not o["hold"]: new.append("always active")
        else:
            o["wset"] = self.ws.value(); new.append(f"to {o['wset']:g}")
        if o["wf"] != M.WF: new.append(f"filter {o['wf']:g} Hz")
        if o["wmax"] != M.WMAX: new.append(f"limit {o['wmax']:g}")
        if o["L"]: new.append(f"L {o['L']:g}")
        base = [SLAVE_NAME["off"] if s == "off" else f"{s} {kc:g}"]
        if ball: base += [f"kct {o['kct']:g}"] + ([f"Smith {th * 1000:.0f}"] if th else [])
        nm = ", ".join([{"speed": "Step", "kick": "Kick", "rest": "Rest"}[t], *new]) + ": " + ", ".join(base)
        self.lab.start(Run(9, nm, dict(test=t, slave=s, kcf=kc, tauI=ti, **o)), M.script_live(t, p, **o), ball)

    def numbers(self, r):
        i = r.info; k = r.t > .05; z = r.th[np.argmin(abs(r.t))]
        n = {"peak": np.abs(M.clean(r.w)[k]).max(), "hoop": np.abs(r.th[k] - z).max()}
        if r.stopped: n["res"] = "unstable" if r.stopped.startswith("The ball swung") else "stopped"
        elif i["test"] == "speed":
            q = M.slave_numbers(r.t, r.w); n["res"] = f"{q['steady']:.2f} rad/s" + (f", with L {q['after']:.2f}" if i["L"] else ""); del n["hoop"]
        elif i["test"] == "kick":
            m = r.tb < M.T_D; ts = M.settle(r.tb[m], r.pb[m]); n["res"] = f"not in {M.T_D:.0f} s" if ts is None else f"inside \u00b15\u00b0 after {ts:.2f} s"
        else: n["res"] = f"largest \u03c8 {np.abs(r.pb[r.tb > 0]).max():.1f}\u00b0, at the end {M.mean(r.tb, r.pb, 3, 4):.1f}\u00b0"
        return n

    def plot(self, rs, main):
        """only the runs of the same test are drawn together"""
        g, t = self.graph, main.info["test"]; rs = [r for r in rs if r.info["test"] == t]; speed = t == "speed"
        g.axes = [("hoop speed \u03c9", "rad/s", 5), ("duty u", "", 3)] if speed else [("ball angle \u03c8", "\u00b0", 5), ("hoop speed \u03c9", "rad/s", 3)]
        for i, (n, u, _) in enumerate(g.axes): g.name(i, n, u)
        a, b = {"speed": (M.T_L, M.T_L + 2), "kick": (M.T_D, M.T_D + M.L_DUR), "rest": (0, M.L_DUR)}[t]
        if any(r.info["L"] for r in rs): g.region(0, a, b, "#C22F3D14"); g.region(1, a, b, "#C22F3D14")
        if speed:
            for r in rs: g.add(0, r.t, r.w, r.color); g.add(1, r.t, r.u, r.color)
            for w in {r.info["wset"] for r in rs}: g.add(0, [-.4, 0, 0, 4], [0, 0, w, w], INK, 1.3, True)
            v = np.concatenate([r.w for r in rs]); u = np.concatenate([r.u for r in rs])
            g.x(-.3, 3.95); g.y(0, min(-.3, v.min()), max(1, v.max() * 1.15)); g.y(1, min(-.05, u.min()), max(.6, u.max())); g.follow(main.t, main.w, (.1, 1.9)); return
        g.region(0, -5, 5, "#1D7F5C1A", True); top = max(np.abs(r.pb).max() for r in rs); w = max(np.abs(r.w).max() for r in rs)
        for r in rs: g.add(0, r.tb, r.pb, r.color); g.add(1, r.t, r.w, r.color)
        for y in {r.info["ref"] for r in rs if r.info["ref"]}: g.add(0, [-1, 0, 0, 7], [0, 0, y, y], INK, 1.3, True)
        kick = t == "kick"; g.x(-1.0 if kick else -.8, 6.5 if kick else 3.9); m = max(60 if kick else 12, top); g.y(0, -m, m); w = max(10 if kick else 3, w); g.y(1, -w, w); g.follow(main.tb, main.pb, (0, 1))


# ------------------------------------------------------------------------------------------- main window
class Lab(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Cascade Lab"); self.resize(1440, 900); self.setMinimumSize(1160, 740)
        self.dev = self.cam = self.tracker = None; self.runs = []; self.made = 0; self.asked = None; self.psi = None; self.last = None; self.t_rx = 0.0
        self.fw = None; self.tick_ref = (0, 0.0); self.folder = downloads_dir() / datetime.now().strftime("%Y-%m-%d_%H%M")
        self.runner = Runner(self); self.runner.done.connect(self.finished); self.runner.state.connect(self.run_state); self.cur = None
        root = QtWidgets.QWidget(objectName="body"); self.setCentralWidget(root); h = QtWidgets.QHBoxLayout(root); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(0)
        side = QtWidgets.QFrame(objectName="side"); side.setFixedWidth(206); s = QtWidgets.QVBoxLayout(side); s.setContentsMargins(0, 20, 0, 14); s.setSpacing(2); h.addWidget(side)
        a = label("Cascade Lab"); a.setStyleSheet("font-size:19px; font-weight:600; padding-left:16px;"); b = label("EE407 Process Control<br>Ball and hoop", "sub"); b.setStyleSheet("padding-left:16px;"); s.addWidget(a); s.addWidget(b); s.addSpacing(14)
        self.nav = QtWidgets.QButtonGroup(self)
        for i, t in enumerate(STEPS):
            if i == 9: s.addSpacing(14)
            q = QtWidgets.QPushButton(f"{i}   {t}", objectName="step", checkable=True); q.setCursor(Qt.PointingHandCursor); self.nav.addButton(q, i); s.addWidget(q)
        s.addStretch(); self.stat = label("Not connected", "sub"); self.stat.setContentsMargins(16, 0, 10, 8); s.addWidget(self.stat)
        w = QtWidgets.QHBoxLayout(); w.setContentsMargins(12, 0, 12, 0); st = QtWidgets.QPushButton("Stop the motor", objectName="stop"); st.setToolTip("Esc"); st.setFocusPolicy(Qt.NoFocus); st.clicked.connect(self.stop); w.addWidget(st); s.addLayout(w)
        self.stack = QtWidgets.QStackedWidget(); h.addWidget(self.stack, 1); self.pages = []
        for P in (Connect, Motor, Slave, Ball, Master, Disturbance, Delay, Design, Results, Live): p = P(self); self.pages.append(p); self.stack.addWidget(p)
        self.nav.idClicked.connect(self.show_page); QtGui.QShortcut(QtGui.QKeySequence(Qt.Key_Escape), self, self.stop)
        self.link_gain()
        self.timer = QtCore.QTimer(self); self.timer.setTimerType(Qt.PreciseTimer); self.timer.timeout.connect(self.loop); self.timer.start(10); self.t_ui = self.t_hb = 0.0
        self.show_page(0); self.values_changed()

    # ---- values
    def link_gain(self):
        """kct is typed once and follows to the next pages"""
        a = [self.pages[i].k for i in (4, 5, 6)]
        a[0].e.textEdited.connect(lambda t: [x.e.setText(t) for x in a[1:]])

    def values_changed(self):
        if len(getattr(self, "pages", [])) == len(STEPS) and hasattr(self, "timer"):
            for p in self.pages: p.update_ready()
            self.save_values()

    def show_page(self, i):
        self.nav.button(i).setChecked(True); self.stack.setCurrentIndex(i); self.pages[i].update_ready()

    # ---- connection
    def send(self, x):
        if self.dev: self.dev.send(x)

    def board_tick(self):
        """estimate of the board clock now (ms)"""
        return self.tick_ref[0] + (time.perf_counter() - self.tick_ref[1]) * 1000

    def disconnect(self):
        self.runner.stop("Disconnected.")
        if self.cam: self.cam.stop(); self.cam = None
        if self.dev: self.dev.close(); self.dev = None
        self.psi = None; self.fw = None

    def connect_real(self):
        self.disconnect(); c = self.pages[0]
        for k in c.rows: c.mark(k, None, "not checked")
        port = find_port()
        if not port: c.mark("board", False, "No board found. Is its USB cable plugged in?"); self.values_changed(); return
        QtWidgets.QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            try: self.dev = Board(port)
            except Exception: c.mark("board", False, f"{port} is in use by another program."); return
            v = self.ask_version()
            if v is None: c.mark("board", False, "The board does not answer. Is the 12 V adapter plugged in?"); self.disconnect(); return
            if v < MIN_FW: c.mark("board", False, f"The board has software {v}, but {MIN_FW} is needed. Call the assistant."); self.disconnect(); return
            c.mark("board", True, f"connected on {port}, software {v}")
            cap, ring, k = scan_cameras()
            if cap is None: c.mark("camera", False, "No camera sees the hoop. Check the cable and the light."); return
            self.start_camera(cap, ring); c.mark("camera", True, f"camera {k + 1} sees the hoop")
        finally:
            QtWidgets.QApplication.restoreOverrideCursor(); self.values_changed()

    def ask_version(self):
        self.send("t 1")
        for _ in range(4):
            self.send("i"); t = time.time()
            while time.time() - t < .3:
                for x in self.dev.lines():
                    if x.startswith("I fw=ballhoop"):
                        try: return float(x.split()[2])
                        except (IndexError, ValueError): pass
                time.sleep(.01)
        return None

    def connect_sim(self):
        self.disconnect(); c = self.pages[0]; self.dev = SimBoard(); self.t_rx = time.perf_counter(); src = SimCamera(self.dev); time.sleep(.1)
        self.start_camera(src, find_ring(cv2.cvtColor(src.read()[1], cv2.COLOR_BGR2GRAY)))
        c.mark("board", True, "simulated setup"); c.mark("camera", True, "simulated camera"); c.mark("dir", True, "correct"); self.values_changed()

    def start_camera(self, src, ring):
        self.tracker = RingTracker(); self.tracker.set_ring(*ring[:3]); self.cam = CameraThread(src, self.tracker, self.send); self.t_rx = time.perf_counter()
        QtCore.QTimer.singleShot(900, self.set_zero)

    def set_zero(self):
        if not self.cam or self.runner.busy(): return
        c = self.pages[0]; f = self.cam.latest()[0]; q = None if f is None else find_ring(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
        if q is None or q[3] > 1.2: c.mark("camera", False, "The ring was not found. Check the light."); return
        self.tracker.set_ring(*q[:3]); self.tracker.offset = 0.0; self._z = []
        c.mark("ball", None, "measuring"); t = QtCore.QTimer(self); t.start(33)
        def take():
            self._z.append(self.cam.latest()[1] if self.cam else None)
            if len(self._z) < 20: return
            t.stop(); v = [x for x in self._z[5:] if x is not None]
            if len(v) < 12: c.mark("ball", False, "The ball was not seen. Put it on the rails at the bottom.")
            elif np.ptp(v) > .04 or abs(np.median(v)) > .35: c.mark("ball", False, "The ball is moving. Wait until it rests and press the button below.")
            else: self.tracker.offset = -float(np.median(v)); c.mark("ball", True, "at rest, set to 0\u00b0")
        t.timeout.connect(take)

    def check_dir(self):
        self.pages[0].mark("dir", None, "moving"); self.send("cal")

    # ---- runs
    def start(self, run, script, ball):
        if self.runner.busy() or not self.dev: return
        if ball and (self.cam is None or self.psi is None): self.cur_page().say("The camera does not see the ball.", "warn"); return
        if ball and not self.dev.simulated and self.cam.fps < 24: self.cur_page().say(f"The camera gives only {self.cam.fps:.0f} pictures per second. Put more light on the hoop (25 are needed).", "warn"); return
        if self.ball_inside(ball) and self.asked != run.step:
            self.asked = run.step; self.cur_page().say("The camera sees the ball in the hoop. Take it out first. If it is already out, press the button again.", "warn"); return
        self.asked = None; self.cur = self.pages[run.step]; self.runner.start(run, script, ball); self.values_changed()

    def ball_inside(self, ball):
        """motor and slave tests are made without the ball; an object seen high on the ring is not the ball"""
        return not ball and self.cam is not None and self.psi is not None and abs(self.psi) < math.radians(30) and not self.dev.simulated

    def cur_page(self): return self.pages[self.stack.currentIndex()]

    def run_state(self, t):
        if self.cur: self.cur.say(t, "hint" if self.runner.busy() else "warn")
        self.values_changed()

    def stop(self):
        self.send("x")
        if self.runner.busy(): self.runner.stop("Stopped by you.")

    def finished(self, r):
        self.made += 1; r.id = self.made; r.sim = bool(self.dev and self.dev.simulated); self.runs.append(r); self.pages[r.step].added(r)
        try: self.save_run(r)
        except OSError as e: self.pages[r.step].say(f"The run could not be saved: {e}", "warn")
        self.values_changed()

    def delete_run(self, r):
        """takes the run out of the results; its files go to the folder "deleted" """
        self.runs.remove(r); d = self.folder / "deleted"
        for f in self.folder.glob(f"run{r.id:02d}_*"):
            try: d.mkdir(exist_ok=True); f.replace(d / f.name)
            except OSError: pass
        self.pages[7].draw(); self.values_changed()

    # ---- main loop
    def loop(self):
        now = time.perf_counter()
        if self.dev:
            rows = []
            for x in self.dev.lines():
                if x.startswith("T "):
                    v = x.split()
                    if len(v) == 12:
                        try: rows.append([int(q) for q in v[1:]])
                        except ValueError: pass
                elif x.startswith("I cal"): self.pages[0].mark("dir", True, "correct")
                elif x.startswith("E cal"): self.pages[0].mark("dir", False, "The hoop did not move. Is the 12 V adapter plugged in?")
            if rows: self.tick_ref = (rows[-1][0], now); self.t_rx = now; self.last = rows[-1]
            if self.cam: self.psi = self.cam.latest()[1]
            self.runner.rows(rows); self.runner.tick()
            if now - self.t_hb > .15: self.send("hb"); self.t_hb = now
            if self.dev.lost or now - self.t_rx > 2.0:
                self.disconnect(); self.pages[0].mark("board", False, "The connection was lost. Check the cables and connect again."); self.show_page(0); self.values_changed()
        if now - self.t_ui > .08: self.t_ui = now; self.draw_live()

    def draw_live(self):
        p, c = self.cur_page(), self.pages[0]; cam = self.cam; vid = getattr(p, "vid", None) or getattr(p, "video", None)
        if cam:
            f, psi, pos = cam.latest(); ok = cam.fps >= 24
            if cam.fps: c.mark("fps", ok, f"{cam.fps:.0f} pictures per second" + ("" if ok else ". More light is needed."))
            if f is not None and isinstance(vid, Video): vid.show_frame(f, (self.tracker.cx, self.tracker.cy, self.tracker.r), pos)
        if hasattr(p, "dia") and self.last and self.dev:
            r = self.last; s = {"w": r[2] / 1000, "u": r[4] / 1000}
            if p.n != 1 and r[8] >= 2: s["wr"] = r[3] / 1000
            if p.n >= 3 and cam and self.psi is not None: s["psi"] = self.psi * D
            if p.n >= 4: s["ps"] = cam.ref * D if cam else 0
            p.dia.config(sig=s, dist=bool(r[9] & F_DIST))
        self.stat.setText("Not connected" if not self.dev else ("Simulated setup" if self.dev.simulated else "Connected") + (f"<br>Camera {cam.fps:.0f} fps" if cam else "<br>No camera"))

    # ---- files
    def result_text(self, r):
        return ",  ".join(f"{n.replace(chr(0x2009), ' ')}: {x if isinstance(x, str) else f.format(x)}" for n, k, f in self.pages[r.step].cols if (x := r.numbers.get(k)) is not None)

    @property
    def simulated_any(self): return any(r.sim for r in self.runs)

    def values(self):
        P = self.pages; return dict(names=P[0].names.text(), K=P[1].K.value(), tau=P[1].tau.value(), kcf_P=P[2].kP.value(), kcf_PI=P[2].kI.value(), tauI=P[2].ti.value(), wn=P[3].wn.value(), zeta=P[3].z.value(), kct=P[4].k.value())

    def save_values(self):
        if self.runs:
            try: (self.folder / "values.json").write_text(json.dumps({**self.values(), "runs": [dict(id=r.id, step=r.step, name=r.name, info=r.info, stopped=r.stopped, sim=r.sim, numbers=r.numbers) for r in self.runs]}, indent=1, default=float), encoding="utf-8")
            except OSError: pass

    def resume(self, folder):
        """opens the runs and the entered values of an earlier session: cascade_lab.py --resume <folder>"""
        d = Path(folder); v = json.loads((d / "values.json").read_text(encoding="utf-8")); P = self.pages; P[0].names.setText(v["names"])
        for f, k in ((P[1].K, "K"), (P[1].tau, "tau"), (P[2].kP, "kcf_P"), (P[2].kI, "kcf_PI"), (P[2].ti, "tauI"), (P[3].wn, "wn"), (P[3].z, "zeta"), (P[4].k, "kct"), (P[5].k, "kct"), (P[6].k, "kct")):
            if v.get(k) is not None: f.e.setText(f"{v[k]:g}")
        for q in v["runs"]:
            r = Run(q["step"], q["name"], q["info"]); r.id, r.stopped, r.sim = q["id"], q["stopped"], q["sim"]
            a = np.genfromtxt(next(d.glob(f"run{r.id:02d}_*.csv")), delimiter=",", skip_header=2); r.t, r.th, r.w, r.wr, r.u, r.psi = a[:, :6].T; r.dist = a[:, 6] > 0; new, k = np.diff(r.psi) != 0, 0
            for i in range(len(new)):                 # the file has no picture numbers: keep a point now and then while the ball rests
                if new[i] or r.t[i + 1] - r.t[k] > .1: new[i] = True; k = i + 1
            r.pictures(new)
            self.runs.append(r); P[r.step].added(r); r.numbers = q.get("numbers") or r.numbers; P[r.step].fill(len(P[r.step].runs()) - 1); self.made = max(self.made, r.id)
        self.folder = d; self.values_changed()

    def save_run(self, r):
        self.folder.mkdir(parents=True, exist_ok=True); base = self.folder / f"run{r.id:02d}_{STEPS[r.step].replace(' ', '_').lower()}"
        with open(base.with_suffix(".csv"), "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f); w.writerow([f"# {STEPS[r.step]}: {r.name}".replace("\u03c4", "tau")]); w.writerow(["t_s", "hoop_angle_deg", "hoop_speed_rad_s", "speed_set_point_rad_s", "duty", "ball_angle_deg", "disturbance_on"])
            for q in zip(r.t, r.th, r.w, r.wr, r.u, r.psi, r.dist): w.writerow([f"{q[0]:.3f}", *(("" if x != x else f"{x:.3f}") for x in q[1:6]), int(q[6])])
        self.pages[r.step].graph.grab().save(str(base.with_suffix(".png")))

    def make_zip(self):
        from export import make
        self.folder.mkdir(parents=True, exist_ok=True); return make(self)

    def closeEvent(self, e): self.disconnect(); e.accept()


def app_():
    sys.setswitchinterval(2e-4)      # the camera thread must not wait for the drawing of the window
    if sys.platform == "win32": ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("metu.ee407.cascadelab")
    a = QtWidgets.QApplication(sys.argv); a.setStyle("Fusion"); a.setStyleSheet(ui.QSS)
    pal = a.palette(); pal.setColor(QtGui.QPalette.Window, QtGui.QColor(ui.BG)); pal.setColor(QtGui.QPalette.Base, QtGui.QColor("white")); pal.setColor(QtGui.QPalette.Text, QtGui.QColor(INK)); a.setPalette(pal)
    ic = Path(getattr(sys, "_MEIPASS", Path(__file__).parent)) / "icon.ico"
    if ic.exists(): a.setWindowIcon(QtGui.QIcon(str(ic)))
    return a


if __name__ == "__main__":
    a = app_(); w = Lab()
    if "--selftest" in sys.argv:
        from selftest import attach
        attach(w, a)
    if "--resume" in sys.argv: w.resume(sys.argv[sys.argv.index("--resume") + 1])
    w.showMaximized() if "--selftest" not in sys.argv else w.show(); sys.exit(a.exec())
