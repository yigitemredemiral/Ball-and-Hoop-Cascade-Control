"""Connection to the setup: real STM32 over FTDI, or a simulated setup that speaks the same protocol."""
import math
import queue
import threading
import time

import numpy as np

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None

BAUD = 460800


def list_ports():
    if serial is None:
        return []
    return [(p.device, p.description) for p in serial.tools.list_ports.comports()]


class SerialDevice:
    """STM32 over a USB-UART (FTDI). Lines are read by a background thread."""

    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.05, write_timeout=0.2)
        self.rx = queue.Queue()
        self._run = True
        self._lock = threading.Lock()
        self.th = threading.Thread(target=self._reader, daemon=True)
        self.th.start()

    def _reader(self):
        buf = b""
        while self._run:
            try:
                data = self.ser.read(4096)
            except Exception:
                self.rx.put("E serial read failed")
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.rx.put(line.decode("ascii", "replace").strip())

    def send(self, line):
        with self._lock:
            try:
                self.ser.write((line + "\n").encode("ascii"))
            except Exception:
                self.rx.put("E serial write failed")

    def lines(self):
        out = []
        while True:
            try:
                out.append(self.rx.get_nowait())
            except queue.Empty:
                return out

    def close(self):
        self._run = False
        try:
            self.send("x")
            time.sleep(0.05)
            self.ser.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
#  Simulated setup: plant + a Python copy of the firmware control loop
# ---------------------------------------------------------------------------
class SimDevice:
    """Runs the ball-and-hoop model and the firmware logic at 1 kHz in a thread."""

    DT = 1e-3

    def __init__(self):
        self.rx = queue.Queue()
        self.lock = threading.Lock()
        # plant (true values, slightly different from the nominal model on purpose)
        self.Km, self.taum, self.dead = 21.0, 0.06, 0.04       # rad/s per duty, s, duty dead zone
        self.mb, self.mc, self.me = 0.30, 86.0, 0.40
        self.psi = 0.0; self.dpsi = 0.0; self.th = 0.0; self.w = 0.0
        self.held = None                                       # ball held by hand (rad) or None
        self.hist = []                                         # (t, psi, theta) for the camera
        # firmware state
        self.p = dict(duty=0.0, wref=0.0, kp=0.06, ti=0.05, ff=0.048, wf=40.0, wmax=15.0, amax=300.0,
                      kv=8.0, kth=1.0, k1=6.32, k2=4.83, k3=19.49, k4=4.35, lp=0.03, xd=0.0, pred=0.0, qz=0.0, hd=0.0,
                      amp=3.0, freq=1.0, mb=0.335, mc=82.5, me=0.403, dir=1.0)
        self.inv = 0
        self.ball_g = 1.0; self.hold_on = False
        self.mode = 0; self.flags = 0; self.tick = 0
        self.theta_f = 0.0; self.w_f = 0.0; self.theta0 = 0.0
        self.pi_int = 0.0; self.wref_rl = 0.0; self.w_int3 = 0.0; self.u3 = 0.0; self.t_sine = 0.0
        self.pulse_amp = 0.0; self.pulse_end = 0
        self.N = 512
        self.w_hist = np.zeros(self.N); self.xm_psi = np.zeros(self.N); self.xm_z = np.zeros(self.N)
        self.xm1 = 0.0; self.xm2 = 0.0; self.oe1 = 0.0; self.oe2 = 0.0
        self.mq = []
        self.psi_last = 0.0; self.dpsi_f = 0.0; self.t_last = 0; self.have_last = False
        self.psi_meas = 0.0; self.psi_hat = 0.0; self.dpsi_hat = 0.0; self.meas_id = 0
        self.hb_tick = 0; self.meas_tick = 0; self._duty = 0.0
        self._derive()
        self._run = True
        self.t0 = time.perf_counter()
        self.th_ = threading.Thread(target=self._loop, daemon=True)
        self.th_.start()
        self.rx.put("I boot ballhoop SIM")
        self.rx.put("I fw=ballhoop SIM as5600=ok status=20 agc=128 errs=0 mode=0 flags=0")

    # ------------------------------------------------------------- interface
    def send(self, line):
        with self.lock:
            self._handle(line.strip())

    def lines(self):
        out = []
        while True:
            try:
                out.append(self.rx.get_nowait())
            except queue.Empty:
                return out

    def close(self):
        self._run = False

    def true_state(self, delay):
        """(psi, theta) as they were `delay` seconds ago, for the simulated camera."""
        with self.lock:
            if not self.hist:
                return 0.0, 0.0
            t_now = self.tick * self.DT
            target = t_now - delay
            i = int(round(target / self.DT)) - self.hist[0][0]
            i = max(0, min(len(self.hist) - 1, i))
            return self.hist[i][1], self.hist[i][2]

    def hold_ball(self, angle):
        with self.lock:
            self.held = angle

    def release_ball(self):
        with self.lock:
            self.held = None

    # ------------------------------------------------------------- firmware
    def _derive(self):
        p = self.p
        self.alpha_w = 1 - math.exp(-2 * math.pi * p["wf"] * self.DT)
        L = min(self.N - 1, int(round(p["lp"] * 1000)))
        A = np.array([[1.0, self.DT], [-p["mc"] * self.DT, 1 - p["mb"] * self.DT]])
        self.phi = np.linalg.matrix_power(A, L)
        self.lp_ms = L
        self.xd_ms = int(round(p["xd"] * 1000))

    def _set_mode(self, m):
        self.flags &= ~0x0F
        self.pi_int = 0.0; self.wref_rl = self.w_f; self.w_int3 = self.w_f; self.u3 = 0.0; self.t_sine = 0.0
        if m in (3, 4, 5):
            self.meas_tick = self.tick
        self.mode = m
        self.rx.put(f"OK m {m}")

    def _handle(self, line):
        t = line.split()
        if not t:
            return
        self.hb_tick = self.tick
        c = t[0]
        if c == "p" and len(t) >= 2:
            try:
                v, ok = float(t[1]), True
            except ValueError:
                v, ok = 0.0, False
            mid = int(float(t[2])) if len(t) >= 3 else 0
            self.mq.append((self.tick, v, mid, ok))
        elif c == "hb":
            pass
        elif c == "x":
            self._set_mode(0)
        elif c == "m" and len(t) >= 2:
            self._set_mode(int(float(t[1])))
        elif c == "z":
            self.theta0 += self.theta_f; self.theta_f = 0.0; self.xm1 = self.xm2 = 0.0; self.oe1 = self.oe2 = 0.0
            self.rx.put("OK z")
        elif c == "?":
            self.rx.put("P " + " ".join(f"{k}={v:.4f}" for k, v in self.p.items()) + f" inv={self.inv}")
        elif c == "i":
            self.rx.put(f"I fw=ballhoop SIM as5600=ok status=20 agc=128 errs=0 mode={self.mode} flags={self.flags:x}")
        elif c == "cal":
            self.rx.put("I cal dtheta=0.412 inv=0")
        elif c == "pulse" and len(t) >= 3:
            self.pulse_amp = float(t[1]); self.pulse_end = self.tick + int(round(float(t[2]) * 1000))
            self.rx.put("OK pulse")
        elif c == "s" and len(t) >= 3:
            if t[1] == "inv":
                self.inv = int(float(t[2])); self.rx.put(f"OK s inv {self.inv}")
            elif t[1] in self.p:
                self.p[t[1]] = float(t[2]); self._derive(); self.rx.put(f"OK s {t[1]} {float(t[2]):.4f}")
            else:
                self.rx.put("E name")
        elif c == "t":
            pass
        else:
            self.rx.put("E cmd")

    def _tick(self):
        p = self.p
        self.tick += 1
        tick = self.tick
        k = tick % self.N
        # ---------------- plant (1 ms)
        duty = self._duty
        du = 0.0 if abs(duty) < self.dead else duty - math.copysign(self.dead, duty)
        dw = (self.Km * du - self.w) / self.taum
        if self.mode == 0:
            dw = -self.w / 0.4                     # coasting hoop with friction
        if self.held is not None:
            self.psi, self.dpsi = self.held, 0.0
        else:
            dd = -self.mb * (self.dpsi - self.w) - self.mc * math.sin(self.psi) + self.me * dw
            self.dpsi += self.DT * dd
            self.psi += self.DT * self.dpsi
        self.w += self.DT * dw
        self.th += self.DT * self.w
        self.hist.append((tick, self.psi, self.th))
        if len(self.hist) > 1000:
            self.hist.pop(0)
        # ---------------- sensor (AS5600, 12 bit)
        q = 2 * math.pi / 4096
        th_meas = p["dir"] * round(self.th / q) * q - self.theta0
        w_raw = (th_meas - self.theta_f) / self.DT
        self.theta_f = th_meas
        self.w_f += self.alpha_w * (w_raw - self.w_f)
        # ---------------- model
        dpsi_m = self.xm2 + p["me"] * self.w_f
        dz = -p["mc"] * self.xm1 - p["mb"] * self.xm2 + p["mb"] * (1 - p["me"]) * self.w_f
        self.xm1 += self.DT * dpsi_m; self.xm2 += self.DT * dz
        self.w_hist[k] = self.w_f; self.xm_psi[k] = self.xm1; self.xm_z[k] = self.xm2
        oz = self.oe2                                   # observer of the model error (as in the firmware)
        self.oe2 += self.DT * (-p["mc"] * self.oe1 - p["mb"] * self.oe2)
        self.oe1 += self.DT * oz
        # ---------------- measurements
        while self.mq and tick - self.mq[0][0] >= self.xd_ms:
            t_a, ps, mid, ok = self.mq.pop(0)
            if ok:
                self.psi_last, self.t_last, self.have_last = ps, tick, True
                self.psi_meas = ps
                j = (tick - self.lp_ms) % self.N if self.lp_ms < self.N else k
                r = (ps - self.xm_psi[j]) - self.oe1
                self.oe1 += 0.91 * r; self.oe2 += 13.2 * r
                self.dpsi_f = self.xm_z[j] + self.oe2 + p["me"] * self.w_hist[j]
                ph, dph = ps, self.dpsi_f
                if p["pred"] > 0.5 and 0 < self.lp_ms < self.N:
                    ph = self.xm1 + self.phi[0, 0] * self.oe1 + self.phi[0, 1] * self.oe2
                    z = self.xm2 + self.phi[1, 0] * self.oe1 + self.phi[1, 1] * self.oe2
                    dph = z + p["me"] * self.w_f
                    self.flags |= 0x20
                else:
                    self.flags &= ~0x20
                self.psi_hat, self.dpsi_hat = ph, dph
                a2 = ph * ph + dph * dph / p["mc"]
                self.ball_g = a2 / (a2 + p["qz"] ** 2) if p["qz"] > 0 else 1.0
                if self.hold_on:
                    self.hold_on = a2 < 4 * p["hd"] ** 2
                else:
                    self.hold_on = a2 < p["hd"] ** 2 and (self.mode == 3 or abs(self.theta_f) < 0.14)
                if self.mode == 5:
                    self.u3 = -(p["k1"] * self.theta_f + p["k2"] * self.w_f + self.ball_g * (p["k3"] * ph + p["k4"] * dph))
                self.meas_tick = tick
                self.flags |= 0x10
            else:
                self.flags &= ~0x10
            self.meas_id = mid
        # ---------------- safety
        if self.mode != 0:
            if tick - self.hb_tick > 1000:
                self.mode = 0; self.flags |= 0x02
            if self.mode in (3, 4, 5) and tick - self.meas_tick > 250:
                self.mode = 0; self.flags |= 0x01
            if abs(self.w_f) > 25:
                self.mode = 0; self.flags |= 0x08
        # ---------------- controllers
        duty, wr = 0.0, 0.0
        m = self.mode
        if m == 1:
            duty = p["duty"]
        elif m == 2:
            wr = p["wref"]
        elif m == 3:
            wr = -p["kv"] * self.ball_g * self.psi_hat
        elif m == 4:
            wr = -p["kv"] * self.ball_g * self.psi_hat - p["kth"] * self.theta_f
        elif m == 5:
            self.w_int3 = max(-p["wmax"], min(p["wmax"], self.w_int3 + self.u3 * self.DT)); wr = self.w_int3
        if m in (3, 4, 5) and self.hold_on:
            wr = 0.0; self.w_int3 = 0.0
        if m == 6:
            self.t_sine += self.DT; wr = p["amp"] * math.sin(2 * math.pi * p["freq"] * self.t_sine)
        if m >= 2:
            if self.pulse_end > tick:
                wr += self.pulse_amp; self.flags |= 0x80
            else:
                self.flags &= ~0x80
            wr = max(-p["wmax"], min(p["wmax"], wr))
            dmax = p["amax"] * self.DT
            self.wref_rl += max(-dmax, min(dmax, wr - self.wref_rl))
            err = self.wref_rl - self.w_f
            u = p["ff"] * self.wref_rl + p["kp"] * (err + self.pi_int / p["ti"])
            if abs(u) < 0.95 or u * err < 0:
                self.pi_int += err * self.DT
            duty = u
            wr = self.wref_rl
        duty = max(-0.95, min(0.95, duty)) if m != 0 else 0.0
        self._duty = duty
        if tick % 5 == 0:
            self.rx.put("T %d %d %d %d %d %d %d %d %d %d %d" % (
                tick, round(self.theta_f * 1000), round(self.w_f * 1000), round(wr * 1000), round(duty * 1000),
                round(self.psi_meas * 1000), round(self.psi_hat * 1000), round(self.dpsi_hat * 1000),
                self.mode, self.flags, self.meas_id))

    def _loop(self):
        while self._run:
            target = int((time.perf_counter() - self.t0) / self.DT)
            n = target - self.tick
            if n > 0:
                with self.lock:
                    for _ in range(min(n, 200)):
                        self._tick()
            time.sleep(0.002)
