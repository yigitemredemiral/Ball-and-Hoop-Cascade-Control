"""Enkoder sensorunu ayarlarken iki kanali canli gosterir. Motoru sadece dugmeyle, %25 gucle calistirir.
Calistirma:  python enkoder_ayar.py"""
import re
import sys
import time
from collections import deque

import serial
from serial.tools import list_ports
from PySide6 import QtCore, QtGui, QtWidgets

DUTY, MAX_RUN, WIN = 0.25, 90, 1.5      # motor power, auto stop (s), averaging window (s)
PAT = re.compile(r"encoder count=(-?\d+) a=(\d) b=(\d) mode=(\d) flags=(\w+)")


class Window(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.s, self.buf, self.v = None, b"", deque()
        self.t_run = self.t_try = self.t_rx = 0.0
        self.setWindowTitle("Enkoder ayarı")
        self.resize(760, 470)
        QtWidgets.QApplication.setStyle("Fusion")
        pal = QtGui.QPalette(QtGui.QColor("#f0f0f0"), QtGui.QColor("#ffffff"))
        for r in (QtGui.QPalette.WindowText, QtGui.QPalette.ButtonText):
            pal.setColor(r, QtGui.QColor("#222"))
        QtWidgets.QApplication.setPalette(pal)
        self.ch = []
        row = QtWidgets.QHBoxLayout()
        for name in ("BEYAZ (B6)", "SARI (B7)"):
            w = QtWidgets.QLabel(alignment=QtCore.Qt.AlignCenter)
            w.name = name
            self.ch.append(w)
            row.addWidget(w)
        self.res = QtWidgets.QLabel(alignment=QtCore.Qt.AlignCenter)
        self.res.setWordWrap(True)
        self.btn = QtWidgets.QPushButton()
        self.btn.setStyleSheet("font-size:22px; padding:14px")
        self.btn.setShortcut("Space")
        self.btn.clicked.connect(self.toggle)
        lay = QtWidgets.QVBoxLayout(self)
        lay.addLayout(row, 3)
        lay.addWidget(self.res, 1)
        lay.addWidget(self.btn)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.step)
        self.timer.start(20)

    def toggle(self):
        if self.t_run:
            self.stop()
        elif self.s:
            self.s.write(f"s duty {DUTY}\nm 1\n".encode())
            self.t_run = time.time()

    def stop(self):
        self.t_run = 0.0
        if self.s:
            self.s.write(b"x\n")

    def say(self, txt, col="#222"):
        self.res.setText(txt)
        self.res.setStyleSheet(f"font-size:22px; font-weight:600; color:{col}")

    def step(self):
        now = time.time()
        try:
            if self.s is None:
                if now - self.t_try < 1:
                    return
                self.t_try = now
                p = [x.device for x in list_ports.comports() if x.vid == 0x0403]
                if not p:
                    raise OSError("FTDI bulunamadı, USB kablosunu tak")
                self.s = serial.Serial(p[0], 460800, timeout=0, write_timeout=0.5)
                self.s.write(b"x\nt 0\n")
                self.t_rx = now
            self.s.write(b"hb\ni\n")
            self.buf += self.s.read(65536)
            *ls, self.buf = self.buf.split(b"\n")
            for l in ls:
                m = PAT.search(l.decode(errors="replace"))
                if m:
                    self.v.append((now, int(m[2]), int(m[3]), int(m[1])))
                    self.t_rx = now
                    if self.t_run and m[4] == "0" and now - self.t_run > 0.5:   # board stopped the motor
                        self.t_run = 0.0
        except (OSError, serial.SerialException) as e:
            if self.s:
                try:
                    self.s.close()
                except OSError:
                    pass
            self.s, self.t_run = None, 0.0
            self.v.clear()
            self.say("COM portu başka bir programda açık" if "denied" in str(e).lower() else f"Bağlantı yok: {e}", "#c62828")
            self.show_channels(False)
            return
        while self.v and now - self.v[0][0] > WIN:
            self.v.popleft()
        if self.t_run and now - self.t_run > MAX_RUN:
            self.stop()
        run = bool(self.t_run)
        self.btn.setText(f"MOTORU DURDUR  ({MAX_RUN - int(now - self.t_run)} s)" if run else "MOTORU ÇALIŞTIR  (boşluk tuşu)")
        good = self.show_channels(run and now - self.t_run > WIN)
        if now - self.t_rx > 1:
            self.say("Karttan veri yok. 12 V ve BOOT0'ı kontrol et.", "#c62828")
        elif not run:
            self.say("Motor kapalı")
        elif now - self.t_run <= WIN:
            self.say("Ölçülüyor...")
        elif good == 2:
            d = abs(self.v[-1][3] - self.v[0][3]) / max(self.v[-1][0] - self.v[0][0], 0.1)
            self.say(f"OLDU! Sayıyor: saniyede {d:.0f} adım" if d > 100 else "İki kanal da çalışıyor ama sayım ilerlemiyor", "#2e7d32" if d > 100 else "#b26a00")
        else:
            self.say("İki kutu da YEŞİL olana kadar sensörü azar azar oynat", "#b26a00")

    def show_channels(self, judge):
        good = 0
        for k, w in enumerate(self.ch):
            if not self.v:
                w.setText(f"{w.name}\n-")
                w.setStyleSheet("font-size:26px; background:#ddd; color:#222; border-radius:12px")
                continue
            hi = 100 * sum(x[k + 1] for x in self.v) / len(self.v)
            if not judge:
                txt, col = f"şu an {self.v[-1][k + 1]}", "#ddd"
            elif hi in (0, 100):
                txt, col = f"TAKILI ({self.v[-1][k + 1]})", "#ffb3b3"
            else:
                good += 1
                txt, col = f"%{hi:.0f}" + ("" if 25 <= hi <= 75 else "  (zayıf)"), "#a8e0b0" if 25 <= hi <= 75 else "#ffe08a"
            w.setText(f"{w.name}\n{txt}")
            w.setStyleSheet(f"font-size:26px; font-weight:600; background:{col}; color:#222; border-radius:12px")
        return good

    def closeEvent(self, e):
        self.timer.stop()
        try:
            if self.s:
                self.s.write(b"x\n")
                time.sleep(0.1)
                self.s.write(b"t 1\nx\n")
                self.s.close()
        except (OSError, serial.SerialException):
            pass
        e.accept()


if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    w = Window()
    w.show()
    sys.exit(app.exec())
