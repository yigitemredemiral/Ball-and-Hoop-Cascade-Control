"""Hoop acisini canli gosterir (AS5600 ya da motor enkoderi). Motoru hic calistirmaz.
Calistirma:  python aci_goster.py        (deneme icin: python aci_goster.py --sim)"""
import math
import re
import sys
import time
from collections import deque

import pyqtgraph as pg
import serial
from serial.tools import list_ports
from PySide6 import QtCore, QtGui, QtWidgets

BAUD = 460800
SPAN = 30.0     # s, graph length


class Board:
    """Reads telemetry; only sends stop, telemetry-on and info commands."""
    def __init__(self):
        ports = [p.device for p in list_ports.comports() if p.vid == 0x0403]
        if not ports:
            raise OSError("FTDI bulunamadı, USB kablosunu tak")
        self.s = serial.Serial(ports[0], BAUD, timeout=0, write_timeout=0.5)
        self.name, self.buf = ports[0], b""
        self.s.write(b"x\nt 1\n")

    def ask_info(self):
        self.s.write(b"i\n")

    def lines(self):
        self.buf += self.s.read(65536)
        *ls, self.buf = self.buf.split(b"\n")
        return [l.decode(errors="replace").strip() for l in ls]

    def close(self):
        try:
            self.s.write(b"x\n")
            self.s.close()
        except (OSError, serial.SerialException):
            pass


class SimBoard:
    """One turn in 6 s, two turns, then still."""
    name = "SİMÜLASYON"

    def __init__(self):
        self.t0 = self.t = time.time()
        self.info = False

    def ask_info(self):
        self.info = True

    def lines(self):
        out = []
        while self.t < time.time():
            self.t += 0.005
            e = self.t - self.t0
            th = 2 * math.pi * min(e / 6, 2)
            out.append(f"T {int(e * 1000)} {int(th * 1000)} 0 0 0 0 0 0 0 0 0")
        if self.info:
            self.info = False
            out.append("I fw=sim as5600=ok status=27 agc=100 mag=2100 errs=0 mode=0 flags=0")
        return out

    def close(self):
        pass


class Dial(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.deg, self.good = 0.0, False
        self.setMinimumSize(320, 320)

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        r = min(self.width(), self.height()) / 2 - 34
        p.translate(self.width() / 2, self.height() / 2)
        p.setPen(QtGui.QPen(QtGui.QColor("#444"), 5))
        p.drawEllipse(QtCore.QPointF(0, 0), r, r)
        p.setFont(QtGui.QFont("Segoe UI", 11))
        for a in range(0, 360, 30):
            x, y = math.sin(math.radians(a)), -math.cos(math.radians(a))
            p.setPen(QtGui.QPen(QtGui.QColor("#444"), 2))
            p.drawLine(QtCore.QPointF(x * (r - 12), y * (r - 12)), QtCore.QPointF(x * r, y * r))
            p.drawText(QtCore.QRectF(x * (r + 18) - 20, y * (r + 18) - 10, 40, 20), QtCore.Qt.AlignCenter, str(a))
        p.rotate(self.deg % 360)
        p.setPen(QtGui.QPen(QtGui.QColor("#1f6feb" if self.good else "#aaa"), 7, QtCore.Qt.SolidLine, QtCore.Qt.RoundCap))
        p.drawLine(QtCore.QPointF(0, 0), QtCore.QPointF(0, -(r - 24)))


class Window(QtWidgets.QWidget):
    def __init__(self, sim=False):
        super().__init__()
        self.sim, self.board = sim, None
        self.abs_deg = self.zero = 0.0
        self.need_zero, self.good = True, False
        self.t_data = self.t_info = self.t_try = 0.0
        self.t, self.y = deque(maxlen=int(SPAN * 200)), deque(maxlen=int(SPAN * 200))
        self.setWindowTitle("Hoop açısı")
        QtWidgets.QApplication.setStyle("Fusion")       # fixed light look, also in Windows dark mode
        pal = QtGui.QPalette(QtGui.QColor("#f0f0f0"), QtGui.QColor("#ffffff"))
        pal.setColor(QtGui.QPalette.WindowText, QtGui.QColor("#222"))
        pal.setColor(QtGui.QPalette.ButtonText, QtGui.QColor("#222"))
        QtWidgets.QApplication.setPalette(pal)
        self.resize(900, 620)
        self.dial = Dial()

        def label(size, bold=False):
            w = QtWidgets.QLabel()
            w.setStyleSheet(f"font-size:{size}px; font-weight:{'700' if bold else '400'}")
            w.setWordWrap(size < 30)
            return w
        self.l_deg, self.l_turn, self.l_mag, self.l_con = label(64, True), label(30), label(17), label(15)
        b = QtWidgets.QPushButton("Sıfırla (boşluk tuşu)")
        b.setStyleSheet("font-size:20px; padding:12px")
        b.setShortcut("Space")
        b.clicked.connect(self.reset)
        side = QtWidgets.QVBoxLayout()
        for w in (self.l_deg, self.l_turn, self.l_mag, self.l_con):
            side.addWidget(w)
        side.addStretch()
        side.addWidget(b)
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.dial, 1)
        top.addLayout(side, 1)
        pg.setConfigOptions(antialias=True, background="w", foreground="#333")
        self.plot = pg.PlotWidget()
        self.plot.setLabel("left", "Açı (derece)")
        self.plot.setLabel("bottom", "Zaman (s)")
        self.plot.showGrid(x=True, y=True, alpha=0.25)
        self.curve = self.plot.plot(pen=pg.mkPen("#1f6feb", width=2))
        lay = QtWidgets.QVBoxLayout(self)
        lay.addLayout(top, 3)
        lay.addWidget(self.plot, 2)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.step)
        self.timer.start(33)

    def reset(self):
        self.need_zero = True
        self.t.clear()
        self.y.clear()

    def drop(self, why):
        if self.board:
            self.board.close()
        self.board, self.good = None, False
        self.l_con.setText(f"Bağlantı yok: {why}")

    def parse(self, line):
        p = line.split()
        if len(p) == 12 and p[0] == "T":
            try:
                t, th = int(p[1]) / 1000, math.degrees(int(p[2]) / 1000)
            except ValueError:
                return
            if self.t and t < self.t[-1]:       # board was reset
                self.reset()
            self.abs_deg = th
            if self.need_zero:
                self.zero, self.need_zero = th, False
            self.t.append(t)
            self.y.append(th - self.zero)
            self.t_data = time.time()
        elif line.startswith("I ") and "encoder" in line:
            self.good = True
            self.l_mag.setText("Sensör: motor enkoderi")
        elif m := re.search(r"as5600=(\w+) status=(\w+) agc=(\d+) mag=(\d+)", line):
            st = int(m[2], 16)
            self.good = m[1] == "ok" and bool(st & 0x20)
            if m[1] != "ok":
                txt, col = "AS5600 cevap vermiyor, kabloları kontrol et", "#c62828"
            elif not self.good:
                txt, col = "Mıknatıs algılanmıyor, açı geçersiz", "#c62828"
            elif st & 0x10:
                txt, col = "Mıknatıs zayıf, biraz yaklaştır", "#b26a00"
            elif st & 0x08:
                txt, col = "Mıknatıs fazla yakın", "#b26a00"
            else:
                txt, col = "Mıknatıs sinyali iyi", "#2e7d32"
            self.l_mag.setText(f"<span style='color:{col}'>{txt}</span><br>Sinyal: {m[4]}")

    def step(self):
        now = time.time()
        try:
            if self.board is None:
                if now - self.t_try < 1.0:
                    return
                self.t_try = now
                self.board = SimBoard() if self.sim else Board()
                self.reset()
                self.t_data = now
            if now - self.t_info > 0.5:
                self.board.ask_info()
                self.t_info = now
            for ln in self.board.lines():
                self.parse(ln)
        except (OSError, serial.SerialException) as e:
            self.drop("COM portu başka bir programda açık olabilir" if "denied" in str(e).lower() else str(e))
            return
        if now - self.t_data > 1.0:
            self.good = False
            self.l_con.setText(f"{self.board.name} açık ama karttan veri yok. 12 V ve BOOT0'ı kontrol et.")
        else:
            self.l_con.setText(f"Bağlı: {self.board.name}, motor kapalı")
        d = self.abs_deg - self.zero
        self.l_deg.setText(f"{d:+.1f}°")
        self.l_deg.setStyleSheet(f"font-size:64px; font-weight:700; color:{'#111' if self.good else '#aaa'}")
        self.l_turn.setText(f"{d / 360:+.2f} tur")
        self.dial.deg, self.dial.good = d, self.good
        self.dial.update()
        if self.t:
            t1 = self.t[-1]
            self.curve.setData([x - t1 for x in self.t], list(self.y))
            self.plot.setXRange(-SPAN, 0, padding=0)

    def closeEvent(self, e):
        self.timer.stop()
        if self.board:
            self.board.close()
        e.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    w = Window("--sim" in sys.argv)
    w.show()
    sys.exit(app.exec())
