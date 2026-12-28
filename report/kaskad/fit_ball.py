"""Finds the ball gain m and the camera delay from the kick at the start of the recorded runs.

The measured hoop speed is the input of the ball model. m, the delay, wn and one friction
term are changed until the model follows the measured ball angle (least squares).
"""
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).parent
DATA = HERE / "../../olcumler/2026-12-26_kaskad"
DEG = 180 / np.pi
ZETA = 0.038                                    # from the free swing


def ball_model(t, w, m, wn, drag):
    """ball angle (rad) for the hoop speed w, starting at rest; steps of 1 ms"""
    psi, z = 0.0, -m * w[0]                     # z = psi' - m w
    out = [psi]
    for i in range(1, len(t)):
        steps = max(1, round((t[i] - t[i - 1]) / 1e-3))
        dt = (t[i] - t[i - 1]) / steps
        for j in range(steps):
            wj = w[i - 1] + (w[i] - w[i - 1]) * j / steps
            dpsi = z + m * wj
            z += dt * (-wn**2 * np.sin(psi) - 2 * ZETA * wn * dpsi + drag * wj)
            psi += dt * dpsi
        out.append(psi)
    return np.array(out)


def fit(path):
    d = np.load(path)
    t, w, tb, pb = d["t"], d["w"], d["tb"], d["pb"] / DEG
    k = (t > t[0] + .05) & (t < 1.0)
    b = (tb > t[0] + .15) & (tb < .9)

    def error(q):
        m, delay, wn, drag = q
        return np.interp(tb[b] - delay, t[k], ball_model(t[k], w[k], m, wn, drag)) - pb[b]

    s = least_squares(error, [.4, .05, 9., .3], bounds=([.1, 0, 7, 0], [1, .2, 11, 3]), x_scale=[.1, .02, 1, 1])
    return s.x[0], s.x[1], DEG * np.sqrt(np.mean(s.fun**2))


if __name__ == "__main__":
    res = [fit(p) for tag in ("free", "master_PI_0", "master_PI_8") for p in sorted(DATA.glob(tag + "__*.npz"))]
    for r in res:
        print("m = %.3f   delay = %.0f ms   rms error = %.1f deg" % (r[0], 1000 * r[1], r[2]))
    (HERE / "fit_ball.json").write_text(json.dumps({"m": [r[0] for r in res], "delay": [r[1] for r in res]}))
