"""Link to the setup: STM32 over FTDI, or the simulated setup. Both speak the protocol in ../firmware/PROTOCOL.md."""
import queue
import threading
import time

import serial
from serial.tools import list_ports

from plant import Core, DT, OFF

BAUD = 460800
MIN_FW = 1.5


def find_port():
    """COM port of the FTDI adapter, or None."""
    for p in list_ports.comports():
        if p.vid == 0x0403:
            return p.device
    return None


class _Base:
    def __init__(self):
        self.rx = queue.Queue()
        self.run = True

    def lines(self):
        out = []
        while True:
            try:
                out.append(self.rx.get_nowait())
            except queue.Empty:
                return out


class Board(_Base):
    simulated = False

    def __init__(self, port):
        super().__init__()
        self.s = serial.Serial(port, BAUD, timeout=0.02, write_timeout=0.3)
        self.lock = threading.Lock()
        self.lost = False
        self.send("x")
        time.sleep(0.15)
        self.s.reset_input_buffer()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        buf = b""
        while self.run:
            try:
                buf += self.s.read(self.s.in_waiting or 1)
            except Exception:
                self.lost = True
                return
            *ls, buf = buf.split(b"\n")
            for x in ls:
                self.rx.put(x.decode("ascii", "replace").strip())

    def send(self, line):
        with self.lock:
            try:
                self.s.write((line + "\n").encode())
            except Exception:
                self.lost = True

    def close(self):
        self.send("x")
        time.sleep(0.05)
        self.run = False
        time.sleep(0.05)
        try:
            self.s.close()
        except Exception:
            pass


class SimBoard(_Base):
    simulated = True
    lost = False

    def __init__(self):
        super().__init__()
        self.c = Core()
        self.lock = threading.Lock()
        self.hist = []
        self.t0 = time.perf_counter()
        threading.Thread(target=self._loop, daemon=True).start()

    def send(self, line):
        t = line.split()
        if not t:
            return
        with self.lock:
            c = self.c
            c.hb = c.tick
            k = t[0]
            if k == "p":
                c.ball(None if t[1] == "x" else float(t[1]), int(t[2]))
            elif k == "x":
                c.set_mode(OFF); c.dist = c.pulse = (0.0, 0)
            elif k == "m":
                c.set_mode(int(t[1]))
            elif k == "z":
                c.zero()
            elif k in ("dist", "pulse"):
                setattr(c, k, (float(t[1]), c.tick + int(float(t[2]) * 1000)))
            elif k == "s":
                c.p[t[1]] = float(t[2]); c.derive()
            elif k == "i":
                self.rx.put(f"I fw=ballhoop 1.5 encoder count={c.cnt} a=1 b=0 mode={c.mode} flags={c.flags:x}")
            elif k == "cal":
                self.rx.put("I cal dtheta=0.900 inv=0")

    def seen(self, latency):
        """ball angle and hoop angle some seconds ago, for the simulated camera"""
        with self.lock:
            if not self.hist:
                return 0.0, 0.0
            return self.hist[max(0, len(self.hist) - 1 - int(latency / DT))]

    def _loop(self):
        while self.run:
            n = int((time.perf_counter() - self.t0) / DT) - self.c.tick
            if n > 0:
                with self.lock:
                    c = self.c
                    for _ in range(min(n, 300)):
                        c.step()
                        self.hist.append((c.pl.psi, c.pl.th))
                        if c.tick % 5 == 0:
                            self.rx.put("T %d %d %d %d %d %d %d %d %d %d %d" % (
                                c.tick, *(round(v * 1000) for v in (c.theta, c.w_f, c.wr if c.mode >= 2 else 0, c.u, c.psi_m, c.psi_h,
                                                                  c.dpsi_h)), c.mode, c.flags, c.mid))
                    if len(self.hist) > 1500:
                        del self.hist[:-600]
            time.sleep(0.002)

    def close(self):
        self.run = False
