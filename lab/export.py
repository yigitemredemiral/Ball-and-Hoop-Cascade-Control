"""results.zip: every graph as a separate vector figure (PDF and SVG), the result tables and the data of the runs."""
import zipfile
from datetime import datetime

import numpy as np
from PySide6 import QtGui, QtSvg
from PySide6.QtCore import QBuffer, QMarginsF, QPointF, QRectF, QSize, QSizeF, Qt

import model as M
from ui import FAINT, FONT, INK, LINE, SOFT

W = 440                          # width of a figure in points: text width of an A4 report


def _ticks(a, b, n=6):
    raw = (b - a) / n
    e = 10 ** np.floor(np.log10(raw))
    s = min((k * e for k in (1, 2, 2.5, 5, 10)), key=lambda x: abs(x - raw))
    k = np.arange(np.ceil(a / s - 1e-9), np.floor(b / s + 1e-9) + 1)
    return [0.0 if i == 0 else i * s for i in k]


def plot(p, r, xr, yr, ylab, curves, xlab=None, band=None, span=None):
    """curves: (t, y, colour, dashed)"""
    f = QtGui.QFont(FONT); f.setPixelSize(9); p.setFont(f)
    X = lambda x: r.left() + (x - xr[0]) / (xr[1] - xr[0]) * r.width()
    Y = lambda y: r.bottom() - (y - yr[0]) / (yr[1] - yr[0]) * r.height()
    if band: p.fillRect(QRectF(QPointF(r.left(), Y(band[1])), QPointF(r.right(), Y(band[0]))), QtGui.QColor("#E8F3EF"))
    if span: p.fillRect(QRectF(QPointF(X(max(span[0], xr[0])), r.top()), QPointF(X(min(span[1], xr[1])), r.bottom())), QtGui.QColor("#FAECEE"))
    for t in _ticks(*xr, min(9, r.width() / 28)):
        p.setPen(QtGui.QPen(QtGui.QColor(LINE), .5)); p.drawLine(QPointF(X(t), r.top()), QPointF(X(t), r.bottom()))
        if xlab: p.setPen(QtGui.QColor(SOFT)); p.drawText(QRectF(X(t) - 25, r.bottom() + 3, 50, 12), Qt.AlignCenter, f"{t:g}")
    for t in _ticks(*yr, max(2, r.height() / 34)):
        p.setPen(QtGui.QPen(QtGui.QColor(LINE), .5)); p.drawLine(QPointF(r.left(), Y(t)), QPointF(r.right(), Y(t)))
        p.setPen(QtGui.QColor(SOFT)); p.drawText(QRectF(r.left() - 44, Y(t) - 6, 40, 12), Qt.AlignRight | Qt.AlignVCenter, f"{t:g}")
    p.save(); p.setClipRect(r)
    for t, y, c, dash in curves:
        t, y = np.asarray(t, float), np.asarray(y, float); k = (t >= xr[0] - .1) & (t <= xr[1] + .1) & np.isfinite(y)
        p.setPen(QtGui.QPen(QtGui.QColor(c), 1.3, dash if isinstance(dash, Qt.PenStyle) else Qt.DashLine if dash else Qt.SolidLine)); p.setBrush(Qt.NoBrush)
        p.drawPolyline([QPointF(X(a), Y(b)) for a, b in zip(t[k], y[k])])
    p.restore(); p.setPen(QtGui.QPen(QtGui.QColor(FAINT), .8)); p.setBrush(Qt.NoBrush); p.drawRect(r)
    p.setPen(QtGui.QColor(INK)); p.save(); p.translate(r.left() - 50, r.center().y()); p.rotate(-90); p.drawText(QRectF(-80, -8, 160, 14), Qt.AlignCenter, ylab); p.restore()
    if xlab: p.drawText(QRectF(r.left(), r.bottom() + 15, r.width(), 13), Qt.AlignCenter, xlab)


def legend(p, x, y, items):
    """items: (name, colour, dashed); returns the height"""
    f = QtGui.QFont(FONT); f.setPixelSize(9); p.setFont(f); fm = QtGui.QFontMetricsF(f); cw = max(fm.horizontalAdvance(n) for n, *_ in items) + 34
    k = max(1, min(len(items), int((W - x - 8) // cw)))
    for i, (n, c, dash) in enumerate(items):
        a, b = x + i % k * cw, y + i // k * 14 + 7
        p.setPen(QtGui.QPen(QtGui.QColor(c), 1.8, dash if isinstance(dash, Qt.PenStyle) else Qt.DashLine if dash else Qt.SolidLine)); p.drawLine(QPointF(a, b), QPointF(a + 18, b))
        p.setPen(QtGui.QColor(INK)); p.drawText(QRectF(a + 23, b - 7, cw, 14), Qt.AlignLeft | Qt.AlignVCenter, n)
    return ((len(items) - 1) // k + 1) * 14


def figures(lab):
    """[(file name, height, draw(p))]"""
    out, P = [], lab.pages; nm = lambda r: r.name + (" (simulated)" if r.sim else "")
    for pg in P[1:8]:
        rs = [r for r in pg.runs() if r.shown]
        if not rs: continue
        C = lambda f, t=lambda r: r.t, rs=rs: [(t(r), f(r), r.color, False) for r in rs]
        ball = C(lambda r: r.pb, lambda r: r.tb); key = [(nm(r), r.color, False) for r in rs]; T = "time (s)"; two = True; band = sp = None
        big = max(60, max(np.abs(r.pb).max() for r in rs))
        if pg.n == 1:
            xr, a, b = (-.5, 1.35), ((0, 10), "hoop speed (rad/s)", C(lambda r: r.w)), ((0, .6), "duty", C(lambda r: r.u)); f = pg.fit(rs[-1])
            if f: a[2].append((f[0], f[1], INK, True)); key.append(("model", INK, True))
        elif pg.n == 2:
            xr, a, b, sp = (-.3, 3.95), ((-.3, 6), "hoop speed (rad/s)", C(lambda r: r.w) + [([-.4, 0, 0, 4], [0, 0, M.W_SET, M.W_SET], INK, True)]), ((-.05, 1), "duty", C(lambda r: r.u)), (M.T_L, M.T_L + 2); key.append(("set point", INK, True))
        elif pg.n == 3:
            two, xr, a, b = False, (-.6, 5.9), ((-45, 45), "ball angle (\u00b0)", ball), None; f = pg.fit(rs[-1])
            if f: k = (rs[-1].tb > .05) & (rs[-1].tb < 4); a[2].append((rs[-1].tb[k], f[0][k], INK, True)); key.append(("model", INK, True))
        elif pg.n == 5:
            z = lambda r: r.th - r.th[np.argmin(abs(r.t))]; m = max(40, max(np.abs(z(r)).max() for r in rs)); xr, a, b, sp = (-.8, 3.9), ((-12, 12), "ball angle (\u00b0)", ball), ((-.15 * m, 1.08 * m), "hoop angle (\u00b0)", C(z)), (0, M.L_DUR)
        elif pg.n == 7:
            q = M.GOALS["peak"]; ref = [(r.tb[r.tb < M.T_D], r.pb[r.tb < M.T_D], FAINT, True) for r in P[4].runs() if r.info.get("kct") == 0][-1:]
            xr, a, b, sp, band = (-1, 6.5), ((-big, big), "ball angle (\u00b0)", ref + ball), ((-11, 11), "speed (rad/s)", C(lambda r: r.w) + [([-1, 6.5], [x, x], "#C22F3D", True) for x in (-q, q)]), (M.T_D, M.T_D + M.L_DUR), (-5, 5)
            if ref: key.append(("controller off", FAINT, True))
            key.append(("speed limit", "#C22F3D", True))
        else: xr, a, b, band = (-1, 4.9), ((-big, big), "ball angle (\u00b0)", ball), ((-10, 10), "speed (rad/s)", C(lambda r: r.w)), (-5, 5)

        def draw(p, xr=xr, a=a, b=b, key=key, two=two, band=band, sp=sp):
            y = 6 + legend(p, 58, 4, key) + 4; h = 170
            plot(p, QRectF(58, y, W - 68, h), xr, *a, None if two else T, band, sp); y += h
            if two: plot(p, QRectF(58, y + 10, W - 68, 72), xr, *b, T, None, sp); y += 82
            return y + 32
        out.append((f"{pg.n}_" + {1: "motor", 2: "slave_loop", 3: "ball", 4: "master_loop", 5: "disturbance", 6: "time_delay", 7: "your_design"}[pg.n], draw))
        if pg.n == 4 and (d := pg.locus_data()) and any(col for *_, col in d["pts"]): out.append(("4_root_locus", lambda p, d=d: root_locus(p, d)))
    return out


def root_locus(p, d):
    """left: the poles of the ball, right: the whole root locus"""
    pts = [q for q in d["pts"] if q[2]]; y = 6 + legend(p, 58, 4, [(f"{n}  {t}", c, False) for (_, n, c), t in zip(pts, d["names"])])
    y += 4; G = "#8A94A3"; (x0, x1), (y0, y1) = d["x"], d["y"]; a, b = QRectF(58, y, 205, 200), QRectF(325, y, W - 335, 200)
    plot(p, a, d["x"], d["y"], "Im s", [([0, 0], [-60, 60], INK, False)] + [(c[:, i].real, c[:, i].imag, G, st) for _, c, i, st, _, _ in d["curves"]], "Re s")
    plot(p, b, (d["left"], 4), (-20, 20), "Im s", [([0, 0], [-60, 60], INK, False), ([-80, 20], [0, 0], INK, False)] + [(c[:, i].real, c[:, i].imag, G, st) for _, c, _, st, _, _ in d["curves"] for i in range(c.shape[1])]
         + [([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], "#C22F3D", False)], "Re s")
    A = lambda r, xr, yr, v: QPointF(r.left() + (v.real - xr[0]) / (xr[1] - xr[0]) * r.width(), r.bottom() - (v.imag - yr[0]) / (yr[1] - yr[0]) * r.height()); B = lambda v: A(b, (d["left"], 4), (-20, 20), v)
    p.setPen(QtGui.QPen(QtGui.QColor(INK), 1.3))
    for *_, zz, pp in d["curves"]:
        for v in pp: q = B(v); [p.drawLine(QPointF(q.x() - 3, q.y() - s * 3), QPointF(q.x() + 3, q.y() + s * 3)) for s in (1, -1)]
        p.setBrush(QtGui.QColor("white")); [p.drawEllipse(B(v), 3, 3) for v in zz]
    f = QtGui.QFont(FONT); f.setPixelSize(9); f.setBold(True); p.setFont(f)
    for v, n, c in pts:
        p.setPen(Qt.NoPen); p.setBrush(QtGui.QColor(c)); q = A(a, d["x"], d["y"], v); p.drawEllipse(q, 7.5, 7.5); [p.drawRect(QRectF(B(w).x() - 2, B(w).y() - 2, 4, 4)) for w in (v, np.conj(v))]
        p.setPen(QtGui.QColor("white")); p.drawText(QRectF(q.x() - 10, q.y() - 7, 20, 14), Qt.AlignCenter, n)
    f.setBold(False); p.setFont(f); p.setPen(QtGui.QColor(SOFT))
    for name, c, i, *_ in d["curves"]:
        k = np.flatnonzero((c[:, i].real < .86 * x0) | (c[:, i].imag > y1 - .5)); q = A(a, d["x"], d["y"], c[k[0] if len(k) else -1, i]); p.drawText(QPointF(q.x() + 5, q.y() - 5), name)
    return y + 232


def tables(lab):
    v = lab.values(); n = lambda k, u="": "-" if v[k] is None else f"{v[k]:g}{u}"
    t = ["EE407 Process Control, Cascade Lab", v["names"], datetime.now().strftime("%d %B %Y"), "", f"Motor      K = {n('K')} rad/s per duty, tau = {n('tau', ' s')}", f"P slave    k_cf = {n('kcf_P')}", f"PI slave   k_cf = {n('kcf_PI')}, tau_I = {n('tauI', ' s')}",
         f"Ball       w_n = {n('wn', ' rad/s')}, zeta = {n('zeta')}"]
    for pg in lab.pages[1:8]:
        if not pg.runs(): continue
        rows = [["Run", "Settings", *[c[0] for c in pg.cols]]]
        for r in pg.runs(): rows.append([str(r.id), r.name + (" (simulated)" if r.sim else ""), *["" if (x := r.numbers.get(k)) is None else x if isinstance(x, str) else f.format(x) for _, k, f in pg.cols]])
        w = [max(len(q[i]) for q in rows) for i in range(len(rows[0]))]
        t += ["", {1: "MOTOR", 2: "SLAVE LOOP", 3: "BALL", 4: "MASTER LOOP", 5: "DISTURBANCE", 6: "TIME DELAY", 7: "YOUR DESIGN"}[pg.n]] + ["   ".join(x.ljust(k) for x, k in zip(q, w)).rstrip() for q in rows]
    return "\n".join(t) + "\n"


def make(lab):
    path = lab.folder / "results.zip"; new = path.with_suffix(".tmp")
    with zipfile.ZipFile(new, "w", zipfile.ZIP_DEFLATED) as z:
        for name, draw in figures(lab):
            dry = QtGui.QPicture(); p = QtGui.QPainter(dry); h = float(np.ceil(draw(p))); p.end()
            f = QBuffer(); f.open(QBuffer.OpenModeFlag.WriteOnly); w = QtGui.QPdfWriter(f); w.setPageSize(QtGui.QPageSize(QSizeF(W, h), QtGui.QPageSize.Point, "", QtGui.QPageSize.ExactMatch)); w.setPageMargins(QMarginsF(0, 0, 0, 0)); w.setResolution(288); w.setTitle(name)
            p = QtGui.QPainter(w); p.scale(4, 4); draw(p); p.end(); z.writestr(f"figures_pdf/{name}.pdf", f.data().data())
            f = QBuffer(); f.open(QBuffer.OpenModeFlag.WriteOnly); s = QtSvg.QSvgGenerator(QtSvg.QSvgGenerator.SvgVersion.Svg11); s.setOutputDevice(f); s.setResolution(72); s.setSize(QSize(W, int(h))); s.setViewBox(QRectF(0, 0, W, h)); s.setTitle(name)
            p = QtGui.QPainter(s); draw(p); p.end(); z.writestr(f"figures_svg/{name}.svg", f.data().data())
        z.writestr("results.txt", tables(lab).encode("utf-8-sig"))
        for r in lab.runs:
            for f in lab.folder.glob(f"run{r.id:02d}_*.csv"): z.write(f, f"data/{f.name}")
    new.replace(path); return path
