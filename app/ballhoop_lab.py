"""EE407 Ball and Hoop Lab: camera tracking, controller settings, guided tests, automatic results.

Run:  python ballhoop_lab.py        (or the packaged BallHoopLab.exe)
"""
import datetime as dt
import json
import math
import os
import sys
import time
from collections import deque

import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets
from matplotlib.backends.backend_pdf import PdfPages

import analysis as an
from device import SerialDevice, SimDevice, list_ports
from vision import CameraThread, RingTracker, SimCamera, find_ring, open_camera

DEG = 180 / math.pi
MODE_ID = {"C1": 3, "C2": 4, "C3": 5}

TESTS = [
    ("Part A: Sensors", [
        ("A1", "Sensor noise", "Hoop and ball at rest. Records 3 s with the motor off and reports the noise of "
                               "theta, omega and psi, and the camera frame rate."),
        ("A2", "Camera latency", "Remove the ball and stick the black marker on the hoop rim near the bottom. "
                                 "The hoop swings sinusoidally; the program compares the marker angle seen by the "
                                 "camera with the encoder angle and finds the delay L."),
    ]),
    ("Part B: Identification", [
        ("B1", "Motor bump test", "Remove the ball. Duty steps of 0.2, 0.4 and 0.6 are applied in open loop. "
                                  "The program fits K_m and tau_m for each step."),
        ("B2", "Free oscillation", "Ball at rest at the bottom. The hoop is held by the speed loop and kicked once "
                                   "by a short speed pulse. The free oscillation of the ball is fitted: omega_n, zeta."),
        ("B3", "Coupling step", "Ball at rest. A hoop speed step of 2 rad/s is applied. The first swing of the ball "
                                "is compared with (e/a) dOmega / omega_n."),
    ]),
    ("Part C: Inner speed loop", [
        ("C1", "Speed steps", "Uses Kp and Ti from the settings. Speed reference steps 0 -> +5 -> -5 -> 0 rad/s. "
                              "Reports rise time, overshoot and steady-state error."),
    ]),
    ("Part D/E: Ball controllers", [
        ("D1", "Controller: impulse test", "Ball at rest. The selected controller is switched on and, at t0, a "
                                           "100 ms, 5 rad/s pulse is added to the speed reference."),
        ("D2", "Controller: release test", "Hold the ball at about 30 degrees with one finger. When the program says "
                                           "READY, let it go: the controller starts the moment the ball moves."),
        ("E1", "Delay sweep", "Impulse test repeated with extra camera delay 0, 20, ..., 140 ms added in the "
                              "firmware. Settling time is plotted against the total delay."),
    ]),
]


def lqr_gain(wn, zeta, me, Q=(4, 1, 100, 2), R=0.1):
    """LQR gain for x = [theta, omega, psi, psi_dot], u = hoop acceleration (Hamiltonian method)."""
    ba, ca = 2 * zeta * wn, wn ** 2
    A = np.array([[0, 1, 0, 0], [0, 0, 0, 0], [0, 0, 0, 1], [0, ba, -ca, -ba]], float)
    B = np.array([[0], [1], [0], [me]], float)
    H = np.block([[A, -B @ B.T / R], [-np.diag(Q), -A.T]])
    w, V = np.linalg.eig(H)
    Vs = V[:, w.real < 0]
    S = np.real(Vs[4:] @ np.linalg.inv(Vs[:4]))
    return (B.T @ S / R).ravel()


def spin(lo, hi, val, dec=3, step=0.01):
    s = QtWidgets.QDoubleSpinBox()
    s.setRange(lo, hi); s.setDecimals(dec); s.setSingleStep(step); s.setValue(val)
    s.setKeyboardTracking(False)
    return s


class VideoLabel(QtWidgets.QLabel):
    clicked = QtCore.Signal(float, float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(480, 360)
        self.setAlignment(QtCore.Qt.AlignCenter)
        self.setStyleSheet("background:#222; color:#aaa")
        self.setText("no camera")
        self.img_size = (640, 480)

    def mousePressEvent(self, e):
        pm = self.pixmap()
        if pm is None or pm.isNull():
            return
        lw, lh = self.width(), self.height()
        pw, ph = pm.width(), pm.height()
        x0, y0 = (lw - pw) / 2, (lh - ph) / 2
        x = (e.position().x() - x0) * self.img_size[0] / pw
        y = (e.position().y() - y0) * self.img_size[1] / ph
        self.clicked.emit(x, y)


class Lab(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("EE407 Ball and Hoop Lab")
        self.resize(1500, 900)
        self.dev = None
        self.cam = None
        self.sim = False
        self.tracker = RingTracker()
        self.calib = None                 # list of clicked points during calibration
        self.live = deque(maxlen=2000)    # last 10 s of telemetry
        self.rec = None
        self.last_tick = 0
        self.script = None
        self.wait_cond = None
        self.runs = []
        self.L_meas = None
        self.wn_meas = None
        self.fit = {}
        self.session = os.path.join(os.path.expanduser("~"), "Documents", "BallHoopLab",
                                    dt.datetime.now().strftime("%Y-%m-%d_%H%M"))
        self._build()
        self._load_settings()
        self.t_poll = QtCore.QTimer(self, interval=20, timeout=self._poll); self.t_poll.start()
        self.t_plot = QtCore.QTimer(self, interval=100, timeout=self._plot); self.t_plot.start()
        self.t_video = QtCore.QTimer(self, interval=40, timeout=self._video); self.t_video.start()
        self.t_hb = QtCore.QTimer(self, interval=200, timeout=lambda: self.send("hb")); self.t_hb.start()
        QtGui.QShortcut(QtGui.QKeySequence("Space"), self, activated=self.stop_all)
        QtGui.QShortcut(QtGui.QKeySequence("Escape"), self, activated=self.stop_all)

    # ================================================================= UI
    def _build(self):
        cw = QtWidgets.QWidget(); self.setCentralWidget(cw)
        root = QtWidgets.QVBoxLayout(cw)

        # ---- top bar
        bar = QtWidgets.QHBoxLayout(); root.addLayout(bar)
        self.cb_port = QtWidgets.QComboBox(); self.cb_port.setMinimumWidth(220)
        b_ref = QtWidgets.QPushButton("Refresh"); b_ref.clicked.connect(self.refresh_ports)
        self.cb_cam = QtWidgets.QComboBox(); self.cb_cam.addItems([f"Camera {i}" for i in range(4)])
        self.b_conn = QtWidgets.QPushButton("Connect"); self.b_conn.clicked.connect(self.toggle_connect)
        self.lb_status = QtWidgets.QLabel("not connected")
        self.b_stop = QtWidgets.QPushButton("STOP  (Space)")
        self.b_stop.setStyleSheet("background:#c62828; color:white; font-weight:bold; font-size:16px; padding:8px 30px")
        self.b_stop.clicked.connect(self.stop_all)
        for w in (QtWidgets.QLabel("Port:"), self.cb_port, b_ref, QtWidgets.QLabel("Camera:"), self.cb_cam,
                  self.b_conn, self.lb_status):
            bar.addWidget(w)
        bar.addStretch(1); bar.addWidget(self.b_stop)
        self.refresh_ports()

        # ---- instruction banner
        self.lb_msg = QtWidgets.QLabel("Connect to the setup to start.")
        self.lb_msg.setStyleSheet("background:#fff8e1; border:1px solid #f0c36d; padding:6px; font-size:14px")
        self.lb_msg.setWordWrap(True)
        root.addWidget(self.lb_msg)

        split = QtWidgets.QSplitter(); root.addWidget(split, 1)

        # ---- left: video + camera tools
        left = QtWidgets.QWidget(); lv = QtWidgets.QVBoxLayout(left)
        self.video = VideoLabel(); self.video.clicked.connect(self.video_click)
        lv.addWidget(self.video, 1)
        g = QtWidgets.QGroupBox("Camera and hoop"); gl = QtWidgets.QGridLayout(g)
        b_cal = QtWidgets.QPushButton("Calibrate ring (3 clicks)"); b_cal.clicked.connect(self.start_calib)
        b_zero_psi = QtWidgets.QPushButton("Ball at rest = 0 deg"); b_zero_psi.clicked.connect(self.zero_psi)
        self.sl_th = QtWidgets.QSlider(QtCore.Qt.Horizontal); self.sl_th.setRange(10, 200); self.sl_th.setValue(80)
        self.sl_th.valueChanged.connect(lambda v: setattr(self.tracker, "thresh", v))
        b_zero = QtWidgets.QPushButton("Zero hoop angle"); b_zero.clicked.connect(lambda: self.send("z"))
        b_dir = QtWidgets.QPushButton("Motor direction check"); b_dir.clicked.connect(self.motor_check)
        self.lb_cam = QtWidgets.QLabel("-")
        gl.addWidget(b_cal, 0, 0); gl.addWidget(b_zero_psi, 0, 1)
        b_auto = QtWidgets.QPushButton("Find ring and zero (ball at rest)"); b_auto.clicked.connect(self.auto_ring)
        gl.addWidget(b_auto, 1, 0, 1, 2)      # the slider is not needed by RingTracker
        gl.addWidget(b_zero, 2, 0); gl.addWidget(b_dir, 2, 1)
        gl.addWidget(self.lb_cam, 3, 0, 1, 2)
        lv.addWidget(g)
        split.addWidget(left)

        # ---- right: tabs
        self.tabs = QtWidgets.QTabWidget(); split.addWidget(self.tabs)
        split.setSizes([560, 940])
        self.tabs.addTab(self._tab_live(), "Live")
        self.tabs.addTab(self._tab_experiment(), "Experiment")
        self.tabs.addTab(self._tab_results(), "Results")
        self.log = QtWidgets.QPlainTextEdit(readOnly=True); self.log.setMaximumBlockCount(3000)
        self.tabs.addTab(self.log, "Log")
        self.tabs.setCurrentIndex(1)

    def _tab_live(self):
        w = pg.GraphicsLayoutWidget(); w.setBackground("w")
        self.pl = []
        names = [("psi [deg]", [("psi_m", "b"), ("psi_hat", "r")]), ("theta [deg]", [("theta", "k")]),
                 ("omega [rad/s]", [("omega", "b"), ("omega_ref", "r")]), ("duty", [("duty", "k")])]
        self.curves = []
        for i, (lab, cs) in enumerate(names):
            p = w.addPlot(row=i, col=0); p.showGrid(x=True, y=True, alpha=0.3); p.setLabel("left", lab)
            p.addLegend(offset=(5, 5))
            if i > 0:
                p.setXLink(self.pl[0])
            self.pl.append(p)
            for nm, col in cs:
                self.curves.append(p.plot(pen=pg.mkPen(col, width=1.5), name=nm))
        self.pl[-1].setLabel("bottom", "t [s]")
        return w

    def _tab_experiment(self):
        w = QtWidgets.QWidget(); h = QtWidgets.QHBoxLayout(w)
        # test list
        self.tree = QtWidgets.QTreeWidget(); self.tree.setHeaderHidden(True); self.tree.setMaximumWidth(270)
        for part, items in TESTS:
            it = QtWidgets.QTreeWidgetItem([part]); self.tree.addTopLevelItem(it)
            for code, name, desc in items:
                c = QtWidgets.QTreeWidgetItem([f"{code}  {name}"]); c.setData(0, QtCore.Qt.UserRole, (code, name, desc))
                it.addChild(c)
            it.setExpanded(True)
        self.tree.currentItemChanged.connect(self.test_selected)
        h.addWidget(self.tree)

        right = QtWidgets.QVBoxLayout(); h.addLayout(right, 1)
        self.lb_desc = QtWidgets.QLabel("Select a test."); self.lb_desc.setWordWrap(True)
        self.lb_desc.setStyleSheet("font-size:13px; padding:4px")
        right.addWidget(self.lb_desc)

        # controller choice
        gc = QtWidgets.QGroupBox("Controller (Part D/E)"); gcl = QtWidgets.QHBoxLayout(gc)
        self.cb_ctrl = QtWidgets.QComboBox(); self.cb_ctrl.addItems(["C1", "C2", "C3"])
        self.ck_pred = QtWidgets.QCheckBox("Predictor"); self.ck_pred.setChecked(True)
        gcl.addWidget(QtWidgets.QLabel("Controller:")); gcl.addWidget(self.cb_ctrl); gcl.addWidget(self.ck_pred)
        gcl.addStretch(1)
        right.addWidget(gc)

        # parameters
        gp = QtWidgets.QGroupBox("Parameters (sent to the STM32 before every test)"); fl = QtWidgets.QGridLayout(gp)
        self.par = {
            "kp": spin(0, 1, 0.106, 4, 0.005), "ti": spin(0.001, 5, 0.095, 3, 0.005), "ff": spin(0, 0.2, 0.0557, 4, 0.002),
            "kv": spin(-50, 50, 8.0, 2, 0.5), "kth": spin(-20, 20, 1.0, 2, 0.1),
            "k1": spin(-200, 200, 6.32, 3, 0.1), "k2": spin(-200, 200, 4.83, 3, 0.1),
            "k3": spin(-200, 200, 19.49, 3, 0.1), "k4": spin(-200, 200, 4.35, 3, 0.1),
            "lp": spin(0, 300, 30, 0, 5), "xd": spin(0, 300, 0, 0, 10),
            "wn": spin(1, 30, 9.0, 2, 0.05), "zeta": spin(0, 1, 0.021, 4, 0.002), "me": spin(0, 2, 0.40, 3, 0.01), "km": spin(0, 100, 0, 2, 0.5),
            "qz": spin(0, 20, 5, 1, 0.5), "hd": spin(0, 15, 4, 1, 0.5),
        }
        labels = {"kp": "Inner loop Kp [duty/(rad/s)]", "ti": "Inner loop Ti [s]", "ff": "Feedforward [duty/(rad/s)]",
                  "kv": "Kv  (C1, C2)", "kth": "K_theta  (C2)", "k1": "K1 (theta)  (C3)", "k2": "K2 (omega)  (C3)",
                  "k3": "K3 (psi)  (C3)", "k4": "K4 (psi dot)  (C3)", "lp": "Predictor latency L [ms]",
                  "xd": "Extra camera delay [ms]", "wn": "Model omega_n [rad/s]", "zeta": "Model zeta",
                  "me": "Model e/a", "km": "Your K_m [rad/s per duty]", "qz": "Quiet zone [deg]", "hd": "Hold below swing [deg]"}
        for i, k in enumerate(self.par):
            r, c = i % 8, (i // 8) * 2
            fl.addWidget(QtWidgets.QLabel(labels[k]), r, c); fl.addWidget(self.par[k], r, c + 1)
        right.addWidget(gp)

        row = QtWidgets.QHBoxLayout()
        self.b_run = QtWidgets.QPushButton("Run test"); self.b_run.setStyleSheet("font-size:15px; padding:8px 24px; background:#2e7d32; color:white")
        self.b_run.clicked.connect(self.run_test)
        self.b_abort = QtWidgets.QPushButton("Abort"); self.b_abort.clicked.connect(self.abort_test)
        b_apply = QtWidgets.QPushButton("Send parameters now"); b_apply.clicked.connect(self.apply_params)
        b_chk = QtWidgets.QPushButton("Check my values"); b_chk.clicked.connect(self.check_values)
        row.addWidget(self.b_run); row.addWidget(self.b_abort); row.addWidget(b_apply); row.addWidget(b_chk); row.addStretch(1)
        right.addLayout(row)

        self.txt_res = QtWidgets.QPlainTextEdit(readOnly=True)
        self.txt_res.setStyleSheet("font-family:Consolas; font-size:13px")
        right.addWidget(self.txt_res, 1)
        return w

    def _tab_results(self):
        w = QtWidgets.QWidget(); v = QtWidgets.QVBoxLayout(w)
        self.tbl = QtWidgets.QTableWidget(0, 4)
        self.tbl.setHorizontalHeaderLabels(["#", "Test", "Settings", "Main result"])
        self.tbl.horizontalHeader().setStretchLastSection(True)
        self.tbl.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.tbl.itemSelectionChanged.connect(self.show_run)
        v.addWidget(self.tbl, 1)
        row = QtWidgets.QHBoxLayout()
        b_cmp = QtWidgets.QPushButton("Compare selected runs"); b_cmp.clicked.connect(self.compare_runs)
        b_dir = QtWidgets.QPushButton("Open results folder"); b_dir.clicked.connect(lambda: os.startfile(self.session) if os.path.isdir(self.session) else None)
        b_pdf = QtWidgets.QPushButton("Export all results to PDF"); b_pdf.clicked.connect(self.export_pdf)
        for b in (b_cmp, b_dir, b_pdf):
            row.addWidget(b)
        row.addStretch(1); v.addLayout(row)
        self.fig_view = QtWidgets.QLabel(); self.fig_view.setAlignment(QtCore.Qt.AlignCenter)
        sc = QtWidgets.QScrollArea(); sc.setWidget(self.fig_view); sc.setWidgetResizable(True)
        v.addWidget(sc, 2)
        return w

    # ================================================================= connection
    def refresh_ports(self):
        self.cb_port.clear()
        for dev, desc in list_ports():
            self.cb_port.addItem(f"{dev}  {desc}", dev)
        self.cb_port.addItem("Simulation (no hardware)", "SIM")

    def toggle_connect(self):
        if self.dev is not None:
            self.disconnect(); return
        port = self.cb_port.currentData()
        try:
            if port == "SIM":
                self.dev = SimDevice(); self.sim = True
                src = SimCamera(self.dev)
                self.tracker.set_ring(320, 240, 0.85 * 170)
            else:
                self.dev = SerialDevice(port); self.sim = False
                src = open_camera(self.cb_cam.currentIndex())
                if not src.isOpened():
                    raise RuntimeError("camera could not be opened")
            self.cam = CameraThread(src, self.tracker, self.send)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Connect", str(e))
            self.disconnect(); return
        self.b_conn.setText("Disconnect")
        self.lb_status.setText("connected (simulation)" if self.sim else f"connected {port}")
        self.send("i"); self.send("x")
        self.apply_params()
        self.msg("Connected. Calibrate the ring if the green circle does not run through the ball, then pick a test.")

    def disconnect(self):
        if self.cam:
            self.cam.stop(); self.cam = None
        if self.dev:
            self.dev.close(); self.dev = None
        self.b_conn.setText("Connect"); self.lb_status.setText("not connected")

    def send(self, line):
        if self.dev is not None:
            self.dev.send(line)

    def stop_all(self):
        self.abort_test()
        self.send("x")
        self.msg("STOPPED. Motor off.")

    def closeEvent(self, e):
        self._save_settings()
        self.stop_all(); self.disconnect()
        super().closeEvent(e)

    # ================================================================= polling
    def _poll(self):
        if self.dev is None:
            return
        for ln in self.dev.lines():
            if ln.startswith("T "):
                try:
                    v = [int(x) for x in ln.split()[1:12]]
                except ValueError:
                    continue
                if len(v) != 11:
                    continue
                self.live.append(v)
                self.last_tick = v[0]
                if self.rec is not None:
                    self.rec.append(v)
                if v[9] & 0x0F:
                    why = []
                    if v[9] & 1: why.append("ball lost")
                    if v[9] & 2: why.append("PC timeout")
                    if v[9] & 4: why.append("encoder failure")
                    if v[9] & 8: why.append("overspeed")
                    self.lb_status.setText("SAFETY STOP: " + ", ".join(why))
            else:
                self.log.appendPlainText(ln)
                if ln.startswith("I cal"):
                    self.msg("Motor direction: " + ln[6:])
        if self.script is not None:
            self._step_script()

    def _plot(self):
        if not self.live:
            return
        a = np.array(self.live, dtype=float)
        t = (a[:, 0] - a[-1, 0]) / 1000
        ys = [a[:, 5] / 1000 * DEG, a[:, 6] / 1000 * DEG, a[:, 1] / 1000 * DEG, a[:, 2] / 1000, a[:, 3] / 1000, a[:, 4] / 1000]
        for c, y in zip(self.curves, ys):
            c.setData(t, y)
        if self.cam:
            self.lb_cam.setText(f"camera {self.cam.fps:.0f} fps   theta {a[-1, 1] / 1000 * DEG:+.1f} deg   "
                                f"omega {a[-1, 2] / 1000:+.2f} rad/s   mode {an.MODES.get(int(a[-1, 8]), '?')}")

    def _video(self):
        if not self.cam:
            return
        frame, psi, pos = self.cam.latest()
        if frame is None:
            return
        img = self.tracker.draw(frame, pos, psi if psi is not None else 0.0)
        if self.calib is not None:
            for p in self.calib:
                import cv2
                cv2.circle(img, (int(p[0]), int(p[1])), 4, (255, 0, 0), -1)
        h, w = img.shape[:2]
        self.video.img_size = (w, h)
        q = QtGui.QImage(img.data, w, h, 3 * w, QtGui.QImage.Format_BGR888)
        self.video.setPixmap(QtGui.QPixmap.fromImage(q).scaled(self.video.size(), QtCore.Qt.KeepAspectRatio))

    # ================================================================= camera tools
    def start_calib(self):
        self.calib = []
        self.msg("Calibration: click 3 points along the path of the BALL CENTRE (move the ball by hand, "
                 "or click the centre of the ball at three positions).")

    def video_click(self, x, y):
        if self.calib is None:
            return
        self.calib.append((x, y))
        if len(self.calib) == 3:
            (x1, y1), (x2, y2), (x3, y3) = self.calib
            d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2))
            if abs(d) < 1e-6:
                self.msg("Points are on a line, try again."); self.calib = []; return
            ux = ((x1**2 + y1**2) * (y2 - y3) + (x2**2 + y2**2) * (y3 - y1) + (x3**2 + y3**2) * (y1 - y2)) / d
            uy = ((x1**2 + y1**2) * (x3 - x2) + (x2**2 + y2**2) * (x1 - x3) + (x3**2 + y3**2) * (x2 - x1)) / d
            r = math.hypot(x1 - ux, y1 - uy)
            self.tracker.set_ring(ux, uy, r)
            self.calib = None
            self._save_settings()
            self.msg(f"Ring set: centre ({ux:.0f}, {uy:.0f}) px, radius {r:.0f} px.")

    def auto_ring(self):
        if not self.cam or self.sim:
            return
        frame, _, _ = self.cam.latest()
        if frame is None:
            self.msg("No picture yet."); return
        q = find_ring(frame if frame.ndim == 2 else frame.mean(2).astype(np.uint8))
        if q is None or q[3] > 3:
            self.msg("Ring not found. Check the light, or use the 3 clicks."); return
        self.tracker.offset = 0.0
        self.tracker.set_ring(*q[:3])
        QtCore.QTimer.singleShot(400, self.zero_psi)

    def zero_psi(self):
        if not self.cam:
            return
        _, psi, _ = self.cam.latest()
        if psi is None:
            self.msg("Ball not found."); return
        self.tracker.offset -= psi
        self._save_settings()
        self.msg(f"Ball angle offset set ({math.degrees(self.tracker.offset):+.1f} deg).")

    def motor_check(self):
        self.msg("Motor direction check: the hoop turns a little.")
        self.send("cal")

    # ================================================================= settings
    def _settings_path(self):
        return os.path.join(os.path.expanduser("~"), "Documents", "BallHoopLab", "settings.json")

    def _save_settings(self):
        s = dict(cx=self.tracker.cx, cy=self.tracker.cy, r=self.tracker.r, offset=self.tracker.offset,
                 thresh=self.tracker.thresh, cam=self.cb_cam.currentIndex())
        os.makedirs(os.path.dirname(self._settings_path()), exist_ok=True)
        with open(self._settings_path(), "w") as f:
            json.dump(s, f)

    def _load_settings(self):
        try:
            with open(self._settings_path()) as f:
                s = json.load(f)
            self.tracker.set_ring(s["cx"], s["cy"], s["r"]); self.tracker.offset = s["offset"]
            self.tracker.thresh = s["thresh"]; self.sl_th.setValue(int(s["thresh"]))
            self.cb_cam.setCurrentIndex(s.get("cam", 0))
        except Exception:
            pass

    def apply_params(self):
        p = {k: s.value() for k, s in self.par.items()}
        for k in ("kp", "ti", "ff", "kv", "kth", "k1", "k2", "k3", "k4", "me"):
            self.send(f"s {k} {p[k]:.5f}")
        self.send(f"s lp {p['lp'] / 1000:.4f}")
        self.send(f"s xd {p['xd'] / 1000:.4f}")
        self.send(f"s mc {p['wn'] ** 2:.4f}")
        self.send(f"s mb {2 * p['zeta'] * p['wn']:.5f}")
        self.send(f"s qz {math.radians(p['qz']):.5f}")
        self.send(f"s hd {math.radians(p['hd']):.5f}")
        self.send(f"s pred {1 if self.ck_pred.isChecked() else 0}")

    # ================================================================= test runner
    def msg(self, s):
        self.lb_msg.setText(s)

    def test_selected(self, cur, _prev):
        data = cur.data(0, QtCore.Qt.UserRole) if cur else None
        if data:
            self.lb_desc.setText(f"<b>{data[0]}  {data[1]}</b><br>{data[2]}")

    def run_test(self):
        if self.dev is None:
            self.msg("Connect first."); return
        if self.script is not None:
            self.msg("A test is running."); return
        it = self.tree.currentItem()
        data = it.data(0, QtCore.Qt.UserRole) if it else None
        if not data:
            self.msg("Select a test in the list."); return
        code = data[0]
        if code in ("A2", "B1"):
            what = "remove the ball and stick the marker near the bottom of the rim" if code == "A2" else "remove the ball"
            if QtWidgets.QMessageBox.question(self, "Before the test", f"Please {what}. Ready?") != QtWidgets.QMessageBox.Yes:
                return
            if code == "A2":
                self.tracker.band = 0.35
        self.apply_params()
        gens = {"A1": self.t_noise, "A2": self.t_latency, "B1": self.t_bump, "B2": self.t_freeosc,
                "B3": self.t_coupling, "C1": self.t_speed, "D1": lambda: self.t_ctrl("impulse"),
                "D2": lambda: self.t_ctrl("release"), "E1": self.t_sweep}
        self.cur_code = code
        self.script = gens[code]()
        self.wait_until = 0.0
        self.wait_cond = None
        self.b_run.setEnabled(False)
        self.txt_res.setPlainText(f"Running {code} {data[1]} ...")

    def abort_test(self):
        if self.script is not None:
            self.script.close(); self.script = None
            self.rec = None
            self.send("m 2"); self.send("s wref 0")
            self.msg("Test aborted. Hoop held at rest.")
        self.b_run.setEnabled(True)
        self.tracker.band = 0.25

    def _step_script(self):
        now = time.perf_counter()
        if now < self.wait_until:
            return
        if self.wait_cond is not None:
            ok = self.wait_cond()
            if not ok and now < self.wait_deadline:
                return
            if not ok:
                self.msg("Condition not met in time. Test aborted.")
                self.abort_test(); return
            self.wait_cond = None
        try:
            y = next(self.script)
        except StopIteration:
            self.script = None; self.b_run.setEnabled(True); self.tracker.band = 0.25
            return
        if callable(y):
            self.wait_cond = y; self.wait_deadline = now + 60
        else:
            self.wait_until = now + float(y)

    # helpers used by the scripts
    def rec_start(self):
        self.rec = []

    def rec_t(self):
        """current time in the recording time base"""
        if not self.rec:
            return 0.0
        return (self.last_tick - self.rec[0][0]) / 1000

    def rec_stop(self):
        d = an.to_arrays(self.rec) if self.rec else None
        self.rec = None
        return d

    def psi_now(self):
        if not self.live:
            return None
        v = self.live[-1]
        return v[5] / 1000 if v[9] & 0x10 else None

    def ball_at_rest(self, secs=1.0, band=1.5):
        n = int(secs * 200)
        if len(self.live) < n:
            return False
        a = np.array(list(self.live)[-n:], dtype=float)
        if not np.all(a[:, 9].astype(int) & 0x10):
            return False
        p = a[:, 5] / 1000 * DEG
        return np.abs(p).max() < band

    def hold(self):
        self.send("s wref 0"); self.send("m 2")

    def finish(self, code, name, res, fig, d, settings="", main="", extra=None):
        os.makedirs(self.session, exist_ok=True)
        idx = len(self.runs) + 1
        base = os.path.join(self.session, f"{idx:02d}_{code}")
        if d is not None:
            an.save_csv(d, base + ".csv")
        png = None
        if fig is not None:
            png = base + ".png"
            fig.savefig(png, dpi=110); fig.savefig(base + ".pdf")
        lines = [f"{code}  {name}   {settings}", ""]
        for k, v in res.items():
            lines.append(f"{k:<42s} {v:10.3f}" if isinstance(v, (int, float)) else f"{k:<42s} {v}")
        txt = "\n".join(lines)
        with open(base + ".txt", "w") as f:
            f.write(txt)
        run = dict(idx=idx, code=code, name=name, settings=settings, main=main, res=res, png=png, d=d,
                   fig=fig, txt=txt, **(extra or {}))
        self.runs.append(run)
        r = self.tbl.rowCount(); self.tbl.insertRow(r)
        for c, s in enumerate([str(idx), f"{code} {name}", settings, main]):
            self.tbl.setItem(r, c, QtWidgets.QTableWidgetItem(s))
        self.txt_res.setPlainText(txt + f"\n\nSaved to {base}.*")
        if png:
            self.fig_view.setPixmap(QtGui.QPixmap(png))
        self.msg(f"{code} finished. Results are shown below and saved; the figure is in the Results tab.")

    def ctrl_label(self):
        c = self.cb_ctrl.currentText()
        p = {k: s.value() for k, s in self.par.items()}
        if c == "C1":
            s = f"C1 Kv={p['kv']:g}"
        elif c == "C2":
            s = f"C2 Kv={p['kv']:g} Kth={p['kth']:g}"
        else:
            s = f"C3 K=[{p['k1']:g} {p['k2']:g} {p['k3']:g} {p['k4']:g}]"
        if self.ck_pred.isChecked():
            s += f" +pred L={p['lp']:g}ms"
        if p["xd"] > 0:
            s += f" xd={p['xd']:g}ms"
        if p["qz"] > 0:
            s += f" qz={p['qz']:g}deg"
        if p["hd"] > 0:
            s += f" hold={p['hd']:g}deg"
        return s

    # ================================================================= test scripts
    def t_noise(self):
        self.send("x"); self.msg("Keep the hoop and the ball still.")
        yield 1.0
        self.rec_start(); yield 3.0
        d = self.rec_stop()
        res, fig = an.sensor_noise(d)
        self.finish("A1", "Sensor noise", res, fig, d, main=f"theta noise {res['theta noise (std) [deg]']:.3f} deg")

    def t_latency(self):
        if self.sim:
            self.cam.src.marker = True
        self.hold(); self.send("z"); yield 1.0
        self.send("s amp 3"); self.send("s freq 1"); self.send("m 6")
        self.msg("Hoop swinging. Keep hands away.")
        yield 1.0
        self.rec_start(); yield 6.0
        d = self.rec_stop()
        self.hold()
        if self.sim:
            self.cam.src.marker = False
        res, fig = an.latency(d)
        if "latency L [ms]" in res:
            self.L_meas = res["latency L [ms]"]
        self.finish("A2", "Camera latency", res, fig, d, main=f"L = {res.get('latency L [ms]', float('nan')):.0f} ms")

    def t_bump(self):
        self.send("x"); yield 0.5
        self.send("s duty 0"); self.send("m 1"); self.rec_start()
        steps = []
        for du in (0.2, 0.4, 0.6):
            self.send("s duty 0"); yield 0.8
            t0 = self.rec_t(); self.send(f"s duty {du}"); yield 2.0
            steps.append((t0, self.rec_t(), du))
        self.send("s duty 0"); yield 0.8
        d = self.rec_stop(); self.send("x")
        res, fig = an.bump(d, steps)
        self.fit["km"] = res.pop("slope of omega_ss vs duty [rad/s]")
        self.fit["dz"] = res.pop("dead zone (duty where omega_ss = 0)")
        for k in [k for k in res if "K_m" in k]:
            res.pop(k)
        self.finish("B1", "Motor bump test", res, fig, d,
                    main=f"tau_m(0.4) = {res.get('duty 0.40: tau_m [ms]', float('nan')):.0f} ms; compute K_m yourself")

    def wait_rest(self):
        self.msg("Waiting for the ball to come to rest at the bottom ...")
        if self.sim:
            self.dev.hold_ball(0.0); self.dev.release_ball()
        return lambda: self.ball_at_rest()

    def t_freeosc(self):
        self.hold(); yield 0.5
        yield self.wait_rest()
        self.send("z"); self.rec_start(); yield 0.5
        t0 = self.rec_t(); self.send("pulse 5 0.1")
        self.msg("Free oscillation, 15 s. Do not touch the setup.")
        yield 15.0
        d = self.rec_stop()
        res, fig = an.free_osc(d, t0)
        if "omega_n [rad/s]" in res:
            self.wn_meas = res["omega_n [rad/s]"]
            self.fit["wn"], self.fit["zeta"] = res["omega_n [rad/s]"], res["zeta"]
        for k in ("period T_d [s]", "omega_n [rad/s]", "log decrement delta", "zeta", "decay ratio first/last"):
            res.pop(k, None)
        self.finish("B2", "Free oscillation", res, fig, d,
                    main=f"{res.get('peaks used', 0)} peaks listed; compute omega_n and zeta yourself")

    def t_coupling(self):
        self.hold(); yield 0.5
        yield self.wait_rest()
        self.send("z"); self.rec_start(); yield 1.0
        t0 = self.rec_t(); self.send("s wref 2")
        yield 3.0
        self.send("s wref 0"); yield 2.0
        d = self.rec_stop()
        wn = self.wn_meas or self.par["wn"].value()
        res, fig = an.coupling(d, t0, 2.0, self.par["me"].value(), wn)
        self.finish("B3", "Coupling step", res, fig, d, main=f"swing {res['first swing measured [deg]']:.1f} deg")

    def t_speed(self):
        self.hold(); self.send("z"); yield 0.5
        self.rec_start(); yield 0.5
        t0 = self.rec_t(); self.send("s wref 5"); yield 1.5
        t1 = self.rec_t(); self.send("s wref -5"); yield 1.5
        self.send("s wref 0"); yield 1.0
        d = self.rec_stop()
        p = self.par
        res, fig = an.speed_steps(d, t0, t1, 5.0)
        self.finish("C1", "Speed steps", res, fig, d, settings=f"Kp={p['kp'].value():g} Ti={p['ti'].value():g}",
                    main=f"rise {res['rise time 10-90% [ms]']:.0f} ms, OS {res['overshoot [%]']:.0f} %")

    def _ctrl_run(self, kind, T=8.0):
        """generator: one controller run; sets self._last = (d, t0, label)"""
        ctrl = self.cb_ctrl.currentText()
        self.hold(); yield 0.5
        if kind == "impulse":
            yield self.wait_rest()
            self.send("z"); self.rec_start()
            self.send(f"m {MODE_ID[ctrl]}"); yield 1.0
            t0 = self.rec_t(); self.send("pulse 5 0.1")
            self.msg(f"{ctrl}: impulse at t0. Recording {T:.0f} s.")
        else:
            self.send("z")
            if self.sim:
                self.dev.hold_ball(math.radians(30))
            self.msg("Hold the ball at about 30 degrees and keep it still ...")
            yield lambda: (self.psi_now() is not None and abs(self.psi_now()) > math.radians(15))
            yield 0.8
            psi_arm = self.psi_now() or 0.0
            self.rec_start()
            self.msg("READY: let the ball go.")
            if self.sim:
                yield 0.7
                self.dev.release_ball()
            yield lambda: (self.psi_now() is not None and abs(self.psi_now() - psi_arm) > math.radians(1.5))
            self.send(f"m {MODE_ID[ctrl]}")
            t0 = self.rec_t()
            self.msg(f"{ctrl} on. Recording {T:.0f} s.")
        t_end = time.perf_counter() + T
        while time.perf_counter() < t_end:
            yield 0.1
            if self.live and (abs(self.live[-1][5]) > 1400 or self.live[-1][8] == 0):   # > 80 deg or safety stop
                break
        d = self.rec_stop()
        self.hold()
        self._last = (d, t0, self.ctrl_label())

    def t_ctrl(self, kind):
        yield from self._ctrl_run(kind)
        d, t0, lab = self._last
        res, fig = an.closed_loop(d, t0, f"{lab}, {kind} test")
        ts = res["settling time (2 deg band) [s]"]
        code = "D1" if kind == "impulse" else "D2"
        self.finish(code, f"Controller {kind}", res, fig, d, settings=lab,
                    main=("t_s = unstable" if not math.isfinite(ts) else f"t_s = {ts:.2f} s") +
                         f", peak {res['peak |psi| [deg]']:.1f} deg, theta_f {res['final hoop angle [deg]']:.0f} deg",
                    extra=dict(t0=t0))

    def t_sweep(self):
        base_L = self.L_meas if self.L_meas is not None else 70.0
        xd0 = self.par["xd"].value()
        pts = []
        for xd in (0, 20, 40, 60, 80, 100, 120, 140):
            self.par["xd"].setValue(xd); self.apply_params()
            self.msg(f"Delay sweep: extra delay {xd} ms")
            yield from self._ctrl_run("impulse", T=7.0)
            d, t0, lab = self._last
            ts = an.settle(d["t"], d["pm"], t0)
            pts.append((base_L + xd, ts))
            self.txt_res.appendPlainText(f"L = {base_L + xd:.0f} ms  ->  t_s = {ts:.2f} s")
            if not math.isfinite(ts) and len(pts) >= 2 and not math.isfinite(pts[-2][1]):
                break
        self.par["xd"].setValue(xd0); self.apply_params()
        lab = self.ctrl_label()
        res, fig = an.delay_sweep(pts, lab)
        last_ok = max([p[0] for p in pts if math.isfinite(p[1])], default=float("nan"))
        self.finish("E1", "Delay sweep", res, fig, None, settings=lab, main=f"stable up to L = {last_ok:.0f} ms",
                    extra=dict(pts=pts))

    def check_values(self):
        """Compare the values the students computed with the program's own fits and LQR."""
        p = {k: s.value() for k, s in self.par.items()}
        out = ["Check of your values", ""]
        def line(name, yours, ref, tol):
            err = abs(yours - ref) / abs(ref) * 100 if ref else float("nan")
            ok = "OK" if err <= tol else "CHECK AGAIN"
            out.append(f"{name:<22s} yours {yours:9.4g}   program {ref:9.4g}   error {err:5.1f} %  {ok}")
        if "km" in self.fit:
            line("K_m [rad/s per duty]", p["km"], self.fit["km"], 10)
            out.append(f"{'dead zone (duty)':<22s} program {self.fit['dz']:.3f}")
        else:
            out.append("Run B1 first for K_m.")
        if "wn" in self.fit:
            line("omega_n [rad/s]", p["wn"], self.fit["wn"], 3)
            line("zeta", p["zeta"], self.fit["zeta"], 25)
        else:
            out.append("Run B2 first for omega_n and zeta.")
        K = lqr_gain(p["wn"], p["zeta"], p["me"])
        out.append("")
        out.append("LQR with your model, Q = diag(4, 1, 100, 2), R = 0.1:")
        for i, k in enumerate(("k1", "k2", "k3", "k4")):
            line(f"K{i + 1}", p[k], K[i], 5)
        txt = "\n".join(out)
        self.txt_res.setPlainText(txt); self.log.appendPlainText(txt)

    # ================================================================= results tab
    def show_run(self):
        rows = sorted({i.row() for i in self.tbl.selectedItems()})
        if len(rows) == 1:
            r = self.runs[rows[0]]
            if r["png"]:
                self.fig_view.setPixmap(QtGui.QPixmap(r["png"]))
            self.txt_res.setPlainText(r["txt"])

    def compare_runs(self):
        rows = sorted({i.row() for i in self.tbl.selectedItems()})
        sw = [self.runs[r] for r in rows if "pts" in self.runs[r]]
        if len(sw) >= 2:
            fig = an.compare_sweeps([(f"#{r['idx']} {r['settings']}", r["pts"]) for r in sw])
            os.makedirs(self.session, exist_ok=True)
            path = os.path.join(self.session, "compare_" + "_".join(str(r["idx"]) for r in sw))
            fig.savefig(path + ".png", dpi=110); fig.savefig(path + ".pdf")
            self.fig_view.setPixmap(QtGui.QPixmap(path + ".png"))
            self.msg(f"Comparison saved to {path}.pdf"); return
        sel = [self.runs[r] for r in rows if self.runs[r]["d"] is not None and "t0" in self.runs[r]]
        if len(sel) < 2:
            self.msg("Select two or more controller runs (D1/D2) in the table."); return
        fig = an.compare([(f"#{r['idx']} {r['settings']}", r["d"], r["t0"]) for r in sel],
                         "Comparison: " + ", ".join(r["code"] for r in sel))
        os.makedirs(self.session, exist_ok=True)
        path = os.path.join(self.session, "compare_" + "_".join(str(r["idx"]) for r in sel))
        fig.savefig(path + ".png", dpi=110); fig.savefig(path + ".pdf")
        self.fig_view.setPixmap(QtGui.QPixmap(path + ".png"))
        self.runs_cmp = getattr(self, "runs_cmp", []) + [fig]
        self.msg(f"Comparison saved to {path}.png")

    def export_pdf(self):
        if not self.runs:
            return
        os.makedirs(self.session, exist_ok=True)
        path = os.path.join(self.session, "all_results.pdf")
        import matplotlib.pyplot as plt
        with PdfPages(path) as pdf:
            for r in self.runs:
                page = plt.figure(figsize=(8.27, 11.69))
                page.text(0.06, 0.97, r["txt"], va="top", family="monospace", fontsize=8)
                if r["png"]:
                    img = plt.imread(r["png"])
                    ax = page.add_axes([0.05, 0.05, 0.9, 0.55]); ax.imshow(img); ax.axis("off")
                pdf.savefig(page); plt.close(page)
            for f in getattr(self, "runs_cmp", []):
                pdf.savefig(f)
        self.msg(f"All results saved to {path}")
        os.startfile(path)


def selftest(w, app):
    """BallHoopLab.exe --selftest: run D1 (C2 + predictor) on the simulated setup, write selftest.txt, quit."""
    w.cb_port.setCurrentIndex(w.cb_port.count() - 1); w.toggle_connect()
    w.cb_ctrl.setCurrentText("C2"); w.ck_pred.setChecked(True); w.par["lp"].setValue(60)
    for i in range(w.tree.topLevelItemCount()):
        top = w.tree.topLevelItem(i)
        for j in range(top.childCount()):
            if top.child(j).data(0, QtCore.Qt.UserRole)[0] == "D1":
                w.tree.setCurrentItem(top.child(j))
    w.run_test()
    out = os.path.join(w.session, "selftest.txt")

    def check():
        if w.script is not None:
            return
        os.makedirs(w.session, exist_ok=True)
        with open(out, "w") as f:
            f.write(w.runs[-1]["txt"] if w.runs else "FAILED: no result")
        w.close(); app.quit()
    t = QtCore.QTimer(w, interval=500, timeout=check)
    QtCore.QTimer.singleShot(2000, t.start)


def main():
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOptions(antialias=True)
    w = Lab(); w.show()
    if "--selftest" in sys.argv:
        selftest(w, app)
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
