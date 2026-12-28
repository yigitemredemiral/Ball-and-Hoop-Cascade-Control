"""Camera capture and ball tracking (dark ball on a white hoop)."""
import math
import threading
import time

import cv2
import numpy as np


class Tracker:
    """Finds the darkest blob inside the ring where the ball (or marker) can be.

    psi is measured from the downward vertical, positive counter-clockwise as seen by the camera.
    """

    def __init__(self):
        self.cx, self.cy, self.r = 320.0, 240.0, 150.0   # ring radius in pixels (ball centre path)
        self.band = 0.25                                  # ring half width, fraction of r
        self.thresh = 80                                  # gray level below which a pixel is "ball"
        self.offset = 0.0                                 # rad, added to psi (zero calibration)
        self.min_area = 30
        self.last = None

    def set_ring(self, cx, cy, r):
        self.cx, self.cy, self.r = float(cx), float(cy), float(r)

    def find(self, frame):
        """Returns (psi or None, (x, y) or None)."""
        g = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        g = cv2.GaussianBlur(g, (5, 5), 0)
        h, w = g.shape
        mask = np.zeros_like(g)
        r_out = int(self.r * (1 + self.band)); r_in = int(self.r * (1 - self.band))
        cv2.circle(mask, (int(self.cx), int(self.cy)), r_out, 255, -1)
        cv2.circle(mask, (int(self.cx), int(self.cy)), max(r_in, 1), 0, -1)
        _, bw = cv2.threshold(g, self.thresh, 255, cv2.THRESH_BINARY_INV)
        bw = cv2.bitwise_and(bw, mask)
        n, lab, stats, cent = cv2.connectedComponentsWithStats(bw, 8)
        if n <= 1:
            self.last = None
            return None, None
        i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        if stats[i, cv2.CC_STAT_AREA] < self.min_area:
            self.last = None
            return None, None
        x, y = cent[i]
        psi = math.atan2(x - self.cx, y - self.cy) + self.offset
        psi = (psi + math.pi) % (2 * math.pi) - math.pi
        self.last = (x, y)
        return psi, (x, y)

    def draw(self, frame, pos, psi):
        out = frame if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        out = out.copy()
        c = (int(self.cx), int(self.cy))
        cv2.circle(out, c, int(self.r), (0, 200, 0), 1)
        cv2.circle(out, c, int(self.r * (1 + self.band)), (0, 120, 0), 1)
        cv2.circle(out, c, int(self.r * (1 - self.band)), (0, 120, 0), 1)
        cv2.line(out, c, (c[0], int(c[1] + self.r * 1.3)), (160, 160, 160), 1)
        if pos is not None:
            p = (int(pos[0]), int(pos[1]))
            cv2.line(out, c, p, (0, 0, 255), 2)
            cv2.circle(out, p, 6, (0, 0, 255), 2)
            cv2.putText(out, f"psi = {math.degrees(psi):+6.1f} deg", (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 0, 255), 2)
        else:
            cv2.putText(out, "ball not found", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        return out


class RingTracker(Tracker):
    """Tracks the ball by how much it darkens the ring compared with the empty hoop at the same angle.

    Shadows and uneven light are part of the learned background, so they are not taken for the ball.
    A fast ball that is blurred by a long exposure is still found. r is the radius of the ball centre path.
    """

    LIMIT = math.radians(110)
    MIN_DARK = 0.25          # fraction of the background brightness that must be missing

    def __init__(self):
        super().__init__()
        self.A = np.arange(-self.LIMIT, self.LIMIT, math.radians(0.5))
        self.bg = None

    def set_ring(self, cx, cy, r):
        super().set_ring(cx, cy, r)
        self.bg = None

    def profile(self, g):
        q = 0.112 * self.r
        o = np.linspace(-q, q, 9)
        a, b = np.meshgrid(o, o)
        k = a * a + b * b <= q * q
        x = self.cx + self.r * np.sin(self.A) + a[k][:, None]
        y = self.cy + self.r * np.cos(self.A) + b[k][:, None]
        h, w = g.shape
        return g[np.clip(y, 0, h - 1).astype(int), np.clip(x, 0, w - 1).astype(int)].mean(0)

    def find(self, frame):
        g = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        s = self.profile(cv2.GaussianBlur(g, (5, 5), 0).astype(np.float32)) + 1.0
        bg = self.bg                              # set_ring() may clear it from the UI thread
        if bg is None:                       # first frame: ball at rest near the bottom, bridge over it
            low = np.abs(self.A) < math.radians(45)
            c = self.A[low][int(np.argmin(s[low]))]
            far = np.abs(self.A - c) > math.radians(22)
            bg = np.interp(self.A, self.A[far], s[far])
        self.bg = bg
        gain = float(np.median(s / bg))      # overall light change since the last frame
        d = np.clip(1.0 - s / (bg * gain), 0.0, None)
        i = int(np.argmax(d))
        if d[i] < self.MIN_DARK:
            self.last = None
            bg += 0.05 * (s - bg)
            return None, None
        near = np.abs(self.A - self.A[i]) < math.radians(12)
        v = np.clip(d[near] - 0.35 * d[i], 0.0, None)
        a = float((v * self.A[near]).sum() / v.sum())
        away = np.abs(self.A - a) > math.radians(25)
        bg[away] += 0.15 * (s[away] - bg[away])
        self.last = (self.cx + self.r * math.sin(a), self.cy + self.r * math.cos(a))
        psi = a + self.offset
        return (psi + math.pi) % (2 * math.pi) - math.pi, self.last


def fit_ring(gray, guess):
    """Fits the dark O-ring circle. guess = (cx, cy, r) in pixels; returns cx, cy, r, median error in pixels."""
    cx, cy, r = guess
    err = 99.0
    for k in range(6):
        span = 0.12 * r if k < 2 else 0.06 * r
        pts = []
        for a in np.radians(np.arange(0, 360, 2.0)):
            if abs((a - math.pi / 2 + math.pi) % (2 * math.pi) - math.pi) < 0.35:
                continue                          # the ball hides the ring here
            q = np.arange(r - span, r + span, 0.5)
            x, y = cx + q * math.cos(a), cy + q * math.sin(a)
            if x.min() < 1 or y.min() < 1 or x.max() > gray.shape[1] - 2 or y.max() > gray.shape[0] - 2:
                continue
            j = int(np.argmin(gray[y.astype(int), x.astype(int)]))
            pts.append((x[j], y[j]))
        p = np.array(pts)
        for _ in range(3):                        # algebraic circle fit, dropping the worst points
            m = np.c_[2 * p, np.ones(len(p))]
            sol = np.linalg.lstsq(m, (p ** 2).sum(1), rcond=None)[0]
            cx, cy = float(sol[0]), float(sol[1])
            r = math.sqrt(sol[2] + cx * cx + cy * cy)
            e = np.abs(np.hypot(p[:, 0] - cx, p[:, 1] - cy) - r)
            err = float(np.median(e))
            p = p[e <= np.percentile(e, 85)]
    return cx, cy, r, err


def find_ring(gray):
    """Finds the ring without a starting guess. Returns cx, cy, r of the BALL CENTRE PATH and the fit error."""
    h, w = gray.shape
    best = None
    for r in (0.40, 0.38, 0.355, 0.33):
        for x in (0.46, 0.50, 0.54):
            for y in (0.38, 0.43, 0.48):
                try:
                    q = fit_ring(gray, (x * w, y * h, r * h))
                except (np.linalg.LinAlgError, ValueError, IndexError):
                    continue
                if 0.27 * h < q[2] < 0.43 * h and (best is None or q[3] < best[3]):
                    best = q
    return None if best is None else (best[0], best[1], 0.886 * best[2], best[3])


class SimCamera:
    """Renders the simulated setup as a camera would see it (white hoop, black ball)."""

    def __init__(self, sim, fps=30, latency=0.035, marker=False):
        self.sim, self.fps, self.latency, self.marker = sim, fps, latency, marker
        self.next_t = time.perf_counter()
        self.cx, self.cy, self.R = 320, 240, 170
        rng = np.random.default_rng(0)
        # a few precomputed noise frames: generating noise for every frame is slow on weak PCs
        self.noise = [rng.normal(0, 3, (480, 640, 3)).astype(np.int16) for _ in range(6)]
        self.k = 0

    def read(self):
        now = time.perf_counter()
        if now < self.next_t:
            time.sleep(self.next_t - now)
        self.next_t = max(self.next_t + 1 / self.fps, time.perf_counter())
        psi, th = self.sim.true_state(self.latency)
        img = np.full((480, 640, 3), 60, np.uint8)
        cv2.circle(img, (self.cx, self.cy), self.R + 25, (235, 235, 235), -1)      # white hoop disk
        cv2.circle(img, (self.cx, self.cy), self.R + 25, (200, 200, 200), 3)
        cv2.circle(img, (self.cx, self.cy), 14, (210, 210, 210), -1)              # magnet post
        rp = 0.85 * self.R
        if self.marker:
            a = th
            x, y = self.cx + rp * math.sin(a), self.cy + rp * math.cos(a)
            cv2.circle(img, (int(x), int(y)), 10, (20, 20, 20), -1)
        else:
            x, y = self.cx + rp * math.sin(psi), self.cy + rp * math.cos(psi)
            cv2.circle(img, (int(x), int(y)), 22, (25, 25, 25), -1)
            cv2.circle(img, (int(x - 6), int(y - 6)), 5, (90, 90, 90), -1)          # highlight
        self.k = (self.k + 1) % len(self.noise)
        img = np.clip(img.astype(np.int16) + self.noise[self.k], 0, 255).astype(np.uint8)
        return True, img

    def release(self):
        pass


class CameraThread:
    """Grabs frames, tracks the ball and sends the angle to the device at once."""

    def __init__(self, source, tracker, send):
        self.src, self.tracker, self.send = source, tracker, send
        self.frame = None
        self.psi = None
        self.pos = None
        self.fid = 0
        self.fps = 0.0
        self._lock = threading.Lock()
        self._run = True
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def _loop(self):
        t_last, n = time.perf_counter(), 0
        while self._run:
            ok, img = self.src.read()
            if not ok or img is None:
                time.sleep(0.01)
                continue
            psi, pos = self.tracker.find(img)
            self.fid = (self.fid + 1) % 65536
            if self.send is not None:
                self.send(f"p {psi:.5f} {self.fid}" if psi is not None else f"p x {self.fid}")
            with self._lock:
                self.frame, self.psi, self.pos = img, psi, pos
            n += 1
            t = time.perf_counter()
            if t - t_last > 1.0:
                self.fps, n, t_last = n / (t - t_last), 0, t

    def latest(self):
        with self._lock:
            return self.frame, self.psi, self.pos

    def stop(self):
        self._run = False
        self.th.join(timeout=1)
        self.src.release()


def open_camera(index):
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 60)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap
