"""Look of the program: colours, small widgets, the block diagram and the graphs."""
import math
import numpy as np
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import QPointF, QRectF, Qt

INK, SOFT, FAINT, LINE, BG, CARD = "#1B2430", "#5B6675", "#98A2B0", "#DDE2E8", "#F3F5F7", "#FFFFFF"
BALL_C, HOOP_C, DUTY_C, DIST_C, OK_C, ACC = "#C4570C", "#1F62B5", "#5B6675", "#C22F3D", "#1D7F5C", "#1F62B5"
RUNS = ["#1F62B5", "#C4570C", "#1D7F5C", "#8A3FA0", "#7A6A12", "#5B6675"]
FONT = "Segoe UI"

QSS = f"""
* {{ font-family: '{FONT}'; font-size: 14px; color: {INK}; }}
QMainWindow, #page, #body {{ background: {BG}; }}
#side {{ background: #18222F; }}
#side QLabel {{ color: #E6EBF1; background: transparent; }}
#side #sub {{ color: #8FA0B4; font-size: 12px; }}
#step {{ text-align: left; padding: 10px 14px; border: none; border-left: 3px solid transparent; color: #AEBBCB; background: transparent; }}
#step:hover {{ background: #202D3D; color: white; }}
#step:checked {{ background: #263548; color: white; border-left: 3px solid #6FA8EE; font-weight: 600; }}
#step:disabled {{ color: #536377; }}
#stop {{ background: {DIST_C}; color: white; font-weight: 600; border: none; border-radius: 6px; padding: 12px; }}
#stop:hover {{ background: #A92533; }}
#card {{ background: {CARD}; border: 1px solid {LINE}; border-radius: 8px; }}
#title {{ font-size: 24px; font-weight: 600; }}
#lead {{ color: {SOFT}; font-size: 14px; }}
#h {{ font-weight: 600; font-size: 15px; }}
#hint {{ color: {SOFT}; font-size: 13px; }}
#warn {{ color: {DIST_C}; font-size: 13px; }}
#good {{ color: {OK_C}; font-size: 13px; }}
#num {{ font-size: 13px; color: {SOFT}; }}
#run {{ background: {ACC}; color: white; border: none; border-radius: 6px; padding: 11px 16px; font-weight: 600; }}
#run:hover {{ background: #184E92; }}
#run:disabled {{ background: #C3CBD5; color: #F3F5F7; }}
QPushButton {{ background: white; border: 1px solid #C6CED8; border-radius: 6px; padding: 7px 12px; }}
QPushButton:hover {{ border-color: {ACC}; }}
QPushButton:disabled {{ color: {FAINT}; }}
#link {{ border: none; background: transparent; color: {ACC}; text-align: left; padding: 4px 0; }}
#link:hover {{ text-decoration: underline; }}
#seg {{ border-radius: 0; border: 1px solid #C6CED8; margin-left: -1px; padding: 7px 6px; }}
#seg:checked {{ background: #E4EDF9; border-color: {ACC}; color: #184E92; font-weight: 600; }}
QLineEdit {{ background: white; border: 1px solid #C6CED8; border-radius: 6px; padding: 7px 9px; selection-background-color: {ACC}; }}
QLineEdit:focus {{ border: 1px solid {ACC}; }}
QLineEdit[bad="true"] {{ border: 1px solid {DIST_C}; background: #FCF1F2; }}
QTableWidget {{ background: white; border: none; gridline-color: #EDF0F3; font-size: 13px; }}
QTableWidget::item {{ padding: 3px 6px; }}
QTableWidget::item:selected {{ background: #EAF1FA; color: {INK}; }}
QHeaderView::section {{ background: white; border: none; border-bottom: 1px solid {LINE}; color: {SOFT}; padding: 5px 6px; font-size: 12px; }}
QScrollArea {{ border: none; background: transparent; }}
QScrollBar:vertical {{ background: transparent; width: 9px; }}
QScrollBar::handle:vertical {{ background: #C6CED8; border-radius: 4px; min-height: 30px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; }}
QToolTip {{ background: {INK}; color: white; border: none; padding: 5px; }}
"""


def label(text="", name="", wrap=True):
    w = QtWidgets.QLabel(text)
    w.setObjectName(name)
    w.setWordWrap(wrap)
    w.setTextFormat(Qt.RichText)
    return w


def card(margin=16, spacing=10):
    f = QtWidgets.QFrame(objectName="card")
    v = QtWidgets.QVBoxLayout(f)
    v.setContentsMargins(margin, margin - 2, margin, margin - 2)
    v.setSpacing(spacing)
    return f, v


class Field(QtWidgets.QWidget):
    """number entry: symbol, box, unit. Comma or point. value() is None while empty or outside the limits."""
    changed = QtCore.Signal()

    def __init__(self, sym, unit, lo, hi, tip=""):
        super().__init__()
        self.lo, self.hi = lo, hi
        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(0, 0, 0, 0)
        s = label(sym, wrap=False)
        s.setFixedWidth(54)
        s.setStyleSheet("font-family:'Cambria Math','Cambria'; font-size:17px; font-style:italic;")
        self.e = QtWidgets.QLineEdit()
        self.e.setFixedWidth(96)
        u = label(unit, "num", wrap=False)
        h.addWidget(s); h.addWidget(self.e); h.addWidget(u); h.addStretch()
        self.setToolTip(tip)
        self.e.textChanged.connect(self._chg)

    def _raw(self):
        try:
            v = float(self.e.text().strip().replace(",", "."))
            return v if math.isfinite(v) else None
        except ValueError:
            return None

    def bad(self):
        v = self._raw()
        return bool(self.e.text().strip()) and (v is None or not self.lo <= v <= self.hi)

    def value(self):
        return None if self.bad() else self._raw()

    def set(self, v):
        self.e.setText("" if v is None else f"{v:g}")

    def _chg(self):
        self.e.setProperty("bad", self.bad())
        self.e.style().unpolish(self.e); self.e.style().polish(self.e)
        self.changed.emit()


class Segment(QtWidgets.QWidget):
    """a few exclusive choices in one row"""
    changed = QtCore.Signal()

    def __init__(self, items, start=0):
        super().__init__()
        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(1, 0, 0, 0); h.setSpacing(0)
        self.g = QtWidgets.QButtonGroup(self)
        self.keys = [k for k, _ in items]
        for i, (_, t) in enumerate(items):
            b = QtWidgets.QPushButton(t, objectName="seg", checkable=True)
            self.g.addButton(b, i); h.addWidget(b, 1)
        self.g.button(start).setChecked(True)
        self.g.idClicked.connect(lambda _: self.changed.emit())

    def value(self):
        return self.keys[self.g.checkedId()]

    def set(self, k):
        self.g.button(self.keys.index(k)).setChecked(True); self.changed.emit()

    def enable(self, k, on):
        self.g.button(self.keys.index(k)).setEnabled(on)


# ------------------------------------------------------------------------------------------- block diagram
class Diagram(QtWidgets.QWidget):
    """The cascade system, drawn as in the lecture notes, with the live signals on the wires."""

    W, H = 1040, 186

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(136)
        self.setMaximumHeight(190)
        self.focus = {"slave", "master"}      # bright parts
        self.slave = "PI"                     # off, P, PI, open (motor driven directly)
        self.txt = {}
        self.sig = {}
        self.dist = False
        self.delay = 0.0
        self.smith = False

    def config(self, **k):
        for a, b in k.items():
            setattr(self, a, b)
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        s = min(self.width() / self.W, self.height() / self.H)
        p.translate((self.width() - s * self.W) / 2, (self.height() - s * self.H) / 2)
        p.scale(s, s)
        p.translate(0, -17)
        m, sl, y = "master" in self.focus, "slave" in self.focus or "motor" in self.focus, 88
        ball = m or "ball" in self.focus
        off, opened = self.slave == "off", self.slave == "open"

        def pen(c, w=1.8, style=Qt.SolidLine):
            p.setPen(QtGui.QPen(QtGui.QColor(c), w, style, Qt.RoundCap, Qt.RoundJoin))

        def font(px, bold=False, it=False, fam=FONT):
            f = QtGui.QFont(fam); f.setPixelSize(px); f.setBold(bold); f.setItalic(it); p.setFont(f)

        def wire(pts, c, on=True, arrow=True, dash=False):
            c = c if on else "#CBD2DA"
            pen(c, 1.9, Qt.DashLine if dash else Qt.SolidLine)
            p.setBrush(Qt.NoBrush)
            p.drawPolyline([QPointF(*q) for q in pts])
            if arrow:
                (x0, y0), (x1, y1) = pts[-2:]
                a = math.atan2(y1 - y0, x1 - x0)
                p.setBrush(QtGui.QColor(c)); p.setPen(Qt.NoPen)
                p.drawPolygon([QPointF(x1, y1)] + [QPointF(x1 - 9 * math.cos(a + d), y1 - 9 * math.sin(a + d)) for d in (.38, -.38)])

        def sym(cx, base, t, color, px=18):
            """symbol with a subscript: "G_ct" is G with ct below"""
            a, _, b = t.partition("_")
            f = QtGui.QFont("Cambria"); f.setPixelSize(px); f.setItalic(True)
            g = QtGui.QFont("Cambria"); g.setPixelSize(int(px * .68)); g.setItalic(True)
            wa, wb = QtGui.QFontMetricsF(f).horizontalAdvance(a), QtGui.QFontMetricsF(g).horizontalAdvance(b)
            x = cx - (wa + wb) / 2
            p.setPen(QtGui.QColor(color)); p.setFont(f); p.drawText(QPointF(x, base), a)
            p.setFont(g); p.drawText(QPointF(x + wa + 1, base + px * .24), b)

        def block(x, w, name, sub, c, on=True, top=y, h=50):
            r = QRectF(x, top - h / 2, w, h)
            pen(c if on else "#CBD2DA", 1.6); p.setBrush(QtGui.QColor("white" if on else "#F7F8FA")); p.drawRoundedRect(r, 5, 5)
            if name: sym(x + w / 2, top - 3 if sub else top + 6, name, INK if on else FAINT)
            if sub:
                p.setPen(QtGui.QColor(SOFT if on else FAINT)); font(12)
                p.drawText(r.adjusted(2, h / 2 - 3, -2, -3), Qt.AlignCenter, sub)

        def summ(x, on, minus=True, top=y):
            pen(INK if on else "#CBD2DA", 1.6); p.setBrush(QtGui.QColor("white")); p.drawEllipse(QPointF(x, top), 10, 10)
            pen(INK if on else "#CBD2DA", 1.3)
            p.drawLine(QPointF(x - 5, top), QPointF(x + 5, top)); p.drawLine(QPointF(x, top - 5), QPointF(x, top + 5))
            if minus:
                font(18, True); p.drawText(QPointF(x + 9, top + 25), "\u2212")

        def name(x, yy, t, key, c, on=True, fmt="{:+.1f}", unit="", al=Qt.AlignHCenter):
            sym(x, yy - 27, t, c if on else FAINT)
            if key in self.sig and on:
                p.setPen(QtGui.QColor(c))
                font(13, True); t = fmt.format(self.sig[key]); t = t[1:] if t[0] in "+-" and float(t) == 0 else t; p.drawText(QRectF(x - 60, yy - 21, 120, 17), al, t + unit)

        # groups
        p.setPen(QtGui.QPen(QtGui.QColor("#9DB7D8" if sl else LINE), 1.2, Qt.DashLine)); p.setBrush(QtGui.QColor("#F1F6FC" if sl else "#FBFCFD"))
        p.drawRoundedRect(QRectF(322, 22, 446, 132), 8, 8)
        font(12, True); p.setPen(QtGui.QColor(HOOP_C if sl else FAINT)); p.drawText(QPointF(334, 40), "SLAVE LOOP" if not opened else "MOTOR ONLY")
        p.setPen(QtGui.QColor(BALL_C if m else FAINT)); p.drawText(QPointF(30, 40), "MASTER LOOP")
        # master path
        wire([(28, y), (90, y)], BALL_C, m); wire([(110, y), (150, y)], BALL_C, m); wire([(262, y), (346, y)], HOOP_C, m or (sl and not opened))
        name(50, y, "\u03c8_set", "ps", BALL_C, m, "{:.0f}", "\u00b0")
        summ(100, m)
        block(150, 112, "G_ct", self.txt.get("master", "P controller"), BALL_C, m)
        name(296, y, "\u03c9_set", "wr", HOOP_C, m or (sl and not opened))
        # slave path
        fb = not off and not opened
        summ(356, sl and fb, fb)
        wire([(366, y), (398, y)], HOOP_C, sl and not opened)
        block(398, 116, "G_cf", self.txt.get("slave", ""), HOOP_C, sl and not opened)
        wire([(514, y), (578, y)], DUTY_C, sl); name(546, y, "u", "u", DUTY_C, sl, "{:+.2f}")
        summ(588, sl, False)
        wire([(588, 34), (588, y - 10)], DIST_C, self.dist)
        sym(604, 48, "L", DIST_C if self.dist else FAINT); font(12)
        p.drawText(QPointF(611, 48), "supply disturbance")
        wire([(598, y), (630, y)], DUTY_C, sl)
        block(630, 100, "G_v", self.txt.get("motor", "motor + hoop"), HOOP_C, sl)
        wire([(730, y), (846, y)], HOOP_C, sl or ball); name(806, y, "\u03c9", "w", HOOP_C, sl or ball)
        # slave feedback
        c = HOOP_C
        if fb:
            wire([(750, y), (750, 138), (356, 138), (356, y + 10)], c, sl)
        else:
            wire([(750, y), (750, 138), (568, 138)], c, False, False); wire([(530, 138), (356, 138), (356, y + 10)], c, False, False)
            wire([(568, 138), (536, 126)], c, False, False)
        font(12); p.setPen(QtGui.QColor(SOFT if sl and fb else FAINT))
        p.drawText(QRectF(440, 139, 220, 15), Qt.AlignCenter, "encoder" if fb else "slave loop open")
        # ball and master feedback
        block(846, 100, "G_p", "ball", BALL_C, ball)
        wire([(946, y), (1022, y)], BALL_C, ball); name(986, y, "\u03c8", "psi", BALL_C, ball, "{:+.1f}", "\u00b0")
        wire([(968, y), (968, 184), (700, 184)], BALL_C, m, True); wire([(480, 184), (100, 184), (100, y + 10)], BALL_C, m)
        r = QRectF(480, 169, 220, 30); font(13)
        pen(BALL_C if m else "#CBD2DA", 1.6); p.setBrush(QtGui.QColor("white" if m else "#F7F8FA")); p.drawRoundedRect(r, 5, 5)
        p.setPen(QtGui.QColor(INK if m else FAINT))
        t = "camera" + (f" + {self.delay*1000:.0f} ms delay" if self.delay else "") + (" + Smith" if self.smith else "")
        p.drawText(r, Qt.AlignCenter, t)
        p.end()


# ------------------------------------------------------------------------------------------- graphs
pg.setConfigOptions(antialias=True, background="w", foreground=SOFT)


class Graph(QtWidgets.QWidget):
    """One or two stacked plots with a common time axis and two cursors that follow a curve."""

    def __init__(self, axes, cursors=True, xlabel="time (s)"):
        super().__init__()
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0); v.setSpacing(4)
        self.g = pg.GraphicsLayoutWidget()
        self.g.ci.layout.setSpacing(6); self.g.ci.setContentsMargins(0, 4, 8, 0)
        v.addWidget(self.g, 1)
        self.p, self.axes = [], axes
        for i, (name, unit, stretch) in enumerate(axes):
            q = self.g.addPlot(row=i, col=0)
            q.getAxis("left").setWidth(74)
            for a in ("left", "bottom"):
                f = QtGui.QFont(FONT); f.setPixelSize(12); q.getAxis(a).setStyle(tickFont=f); q.getAxis(a).setPen(LINE); q.getAxis(a).setTextPen(SOFT)
            q.getAxis("left").enableAutoSIPrefix(False); q.getAxis("bottom").enableAutoSIPrefix(False); q.showGrid(x=True, y=True, alpha=.13); q.setMenuEnabled(False); q.hideButtons()
            self.g.ci.layout.setRowStretchFactor(i, stretch)
            if i: q.setXLink(self.p[0])
            if i < len(axes) - 1: q.getAxis("bottom").setStyle(showValues=False)
            self.p.append(q); self.name(i, name, unit)
        self.p[-1].setLabel("bottom", xlabel, **{"font-size": "10pt", "color": INK})
        self.items, self.main, self.cur = [], None, []
        self.read = label("", "num")
        self.read.setMinimumHeight(20)
        v.addWidget(self.read)
        if cursors:
            for nm, c in (("1", "#111827"), ("2", "#6B7280")):
                ln = pg.InfiniteLine(pos=0, angle=90, movable=True, pen=pg.mkPen(c, width=1.4, style=Qt.DashLine), hoverPen=pg.mkPen(ACC, width=2.4), label=nm,
                                     labelOpts=dict(position=.93, color="w", fill=c))
                dot = pg.ScatterPlotItem(size=9, brush=c, pen="w")
                ln.setZValue(20); dot.setZValue(21); ln.sigPositionChanged.connect(self._read)
                self.p[0].addItem(ln); self.p[0].addItem(dot); self.cur.append((ln, dot)); ln.hide(); dot.hide()

    def name(self, k, name, unit):
        """axis label; the lower plot is short, so its unit goes to a second line"""
        self.p[k].setLabel("left", name + (("<br>" if k else " ") + f"({unit})" if unit else ""), **{"font-size": "10pt", "color": INK})

    def clear(self):
        for q, it in self.items: q.removeItem(it)
        self.items = []; self.main = None
        for ln, d in self.cur: ln.hide(); d.hide()
        self.read.setText("")

    def add(self, k, t, y, color, width=2.0, dash=False, name=None):
        it = pg.PlotDataItem(t, y, pen=pg.mkPen(color, width=width, style=Qt.DashLine if dash else Qt.SolidLine), connect="finite")
        self.p[k].addItem(it); self.items.append((self.p[k], it)); return it

    def region(self, k, a, b, color, vertical=False):
        it = pg.LinearRegionItem((a, b), "horizontal" if vertical else "vertical", movable=False, brush=pg.mkBrush(color), pen=pg.mkPen(None))
        it.setZValue(-10); self.p[k].addItem(it); self.items.append((self.p[k], it))

    def hline(self, k, y, color, a=None, b=None):
        a, b = (-60, 60) if a is None else (a, b)
        self.add(k, [a, b], [y, y], color, 1.3, True)

    def follow(self, t, y, at=None):
        """curve that the cursors read; keeps the cursors where the user put them"""
        fresh = self.main is None and not getattr(self, "_placed", False)
        ok = np.isfinite(y)
        self.main = (np.asarray(t)[ok], np.asarray(y)[ok])
        for i, (ln, d) in enumerate(self.cur):
            if fresh and at: ln.setValue(at[i])
            ln.show(); d.show()
        self._placed = True
        self._read()

    def _read(self):
        if self.main is None or not len(self.main[0]): return
        t, y = self.main; v = []
        for ln, d in self.cur:
            x = min(max(ln.value(), t[0]), t[-1]); yy = float(np.interp(x, t, y)); d.setData([x], [yy]); v.append((x, yy))
        u = self.axes[0][1]
        (a, ya), (b, yb) = v
        self.read.setText(f"Cursor <b>1</b>: {a:.3f} s, {ya:.2f} {u} &nbsp;&nbsp;&nbsp; Cursor <b>2</b>: {b:.3f} s, {yb:.2f} {u} "
                          f"&nbsp;&nbsp;&nbsp; difference: <b>{b-a:.3f} s, {yb-ya:+.2f} {u}</b>")

    def x(self, a, b): self.p[0].setXRange(a, b, padding=0)
    def y(self, k, a, b): self.p[k].setYRange(a, b, padding=.04)


class Video(QtWidgets.QLabel):
    def __init__(self, w=300):
        super().__init__(alignment=Qt.AlignCenter)
        self.setMinimumSize(w, int(w * .75)); self.setStyleSheet("background:#20262E; border-radius:6px; color:#98A2B0;")
        self.setText("no camera")

    def show_frame(self, img, ring=None, pos=None):
        h, w = img.shape[:2]
        q = QtGui.QImage(img.data, w, h, 3 * w, QtGui.QImage.Format_BGR888).copy()
        p = QtGui.QPainter(q); p.setRenderHint(QtGui.QPainter.Antialiasing)
        if ring:
            p.setPen(QtGui.QPen(QtGui.QColor("#4CC38A"), 2, Qt.DashLine)); p.drawEllipse(QPointF(ring[0], ring[1]), ring[2], ring[2])
            if pos:
                p.setPen(QtGui.QPen(QtGui.QColor("#FF9A3D"), 3)); p.drawLine(QPointF(ring[0], ring[1]), QPointF(*pos)); p.drawEllipse(QPointF(*pos), 24, 24)
        p.end()
        self.setPixmap(QtGui.QPixmap.fromImage(q).scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
