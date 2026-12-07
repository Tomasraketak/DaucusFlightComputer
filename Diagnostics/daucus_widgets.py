"""
Daucus — Shared PyQt6 widgets & VoltinoLabs dark theme styling.

Pure QPainter widgets (no OpenGL or matplotlib required):
  - RocketView  : 3-D wireframe rocket in pad-ENU with parachute deployment visual
  - TiltBubble  : bull's-eye tilt indicator
  - PadMap      : 2-D pad-relative (East/North) trajectory & position map
  - StripChart  : multi-series time chart for live telemetry & downloaded flight logs
  - Card, button, chip, label, set_chip : VoltinoLabs UI building blocks
"""
from __future__ import annotations

import math
from collections import deque
from PyQt6 import QtCore, QtGui, QtWidgets
from PyQt6.QtCore import Qt

# ---------------------------------------------------------------------------
#  VoltinoLabs design tokens (consistent with Daidalos Diagnostics)
# ---------------------------------------------------------------------------
C = {
    "bg": "#161826",
    "bg_raised": "#1c1e2b",
    "surface": "#232532",
    "text": "#e9e9ed",
    "muted": "#b2b6ca",
    "subtle": "#75798c",
    "line": "rgba(233, 233, 237, 0.10)",
    "line_strong": "rgba(233, 233, 237, 0.18)",
    "accent": "#f5a51c",
    "accent_soft": "#ffcf7a",
    "accent_tint": "rgba(245, 165, 28, 0.12)",
    "positive": "#5dd39e",
    "danger": "#f2777a",
    "danger_tint": "rgba(242, 119, 122, 0.14)",
    "cyan": "#4dd2ff",
}

QSS = f"""
QWidget {{
    background: {C['bg']};
    color: {C['text']};
    font-size: 13px;
}}
QToolTip {{
    background: {C['surface']}; color: {C['text']};
    border: 1px solid {C['line_strong']}; padding: 6px;
}}
QFrame#card {{
    background: {C['bg_raised']};
    border: 1px solid {C['line']};
    border-radius: 14px;
}}
QFrame#card QWidget {{ background: transparent; }}
QFrame#header {{
    background: {C['bg']};
    border-bottom: 1px solid {C['line']};
}}
QLabel#kicker {{
    color: {C['accent_soft']};
    font-size: 11px; font-weight: 600; letter-spacing: 1.4px;
}}
QLabel#title {{ font-size: 20px; font-weight: 500; }}
QLabel#wordAccent {{ font-size: 20px; font-weight: 600; color: {C['accent']}; }}
QLabel#cardTitle {{ font-size: 15px; font-weight: 600; }}
QLabel#muted {{ color: {C['muted']}; }}
QLabel#subtle {{ color: {C['subtle']}; font-size: 12px; }}
QLabel#value {{ color: {C['text']}; font-size: 13px; font-family: "JetBrains Mono", Menlo, Consolas, monospace; }}
QLabel#big {{ font-size: 22px; font-weight: 600; font-family: "JetBrains Mono", Menlo, Consolas, monospace; }}

QLabel#chip {{
    border: 1px solid {C['line_strong']}; border-radius: 6px;
    padding: 3px 8px; color: {C['muted']}; font-size: 12px;
}}
QLabel#chip[state="ok"]   {{ color: {C['positive']}; border-color: rgba(93, 211, 158, 0.50); }}
QLabel#chip[state="bad"]  {{ color: {C['danger']};   border-color: rgba(242, 119, 122, 0.55); }}
QLabel#chip[state="warn"] {{ color: {C['accent']};   border-color: rgba(245, 165, 28, 0.55); }}
QLabel#chip[state="hot"]  {{ color: {C['bg']}; background: {C['danger']}; border-color: {C['danger']}; font-weight: 600; }}

QPushButton {{
    background: transparent; color: {C['muted']};
    border: 1px solid {C['line_strong']}; border-radius: 8px;
    padding: 6px 12px; font-weight: 500;
}}
QPushButton:hover {{ color: {C['text']}; border-color: rgba(233, 233, 237, 0.35); }}
QPushButton:disabled {{ color: rgba(178, 182, 202, 0.40); border-color: rgba(233, 233, 237, 0.08); }}
QPushButton[kind="primary"] {{ color: {C['accent']}; border-color: {C['accent']}; }}
QPushButton[kind="primary"]:hover {{ background: {C['accent_tint']}; }}
QPushButton[kind="danger"] {{ color: {C['danger']}; border-color: {C['danger']}; }}
QPushButton[kind="danger"]:hover {{ background: {C['danger_tint']}; }}

QTabWidget::pane {{ border: none; }}
QTabBar::tab {{
    background: transparent; color: {C['muted']};
    padding: 8px 16px; border-bottom: 2px solid transparent; font-weight: 500;
}}
QTabBar::tab:selected {{ color: {C['accent']}; border-bottom-color: {C['accent']}; }}
QTabBar::tab:hover {{ color: {C['text']}; }}

QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {{
    background: {C['surface']}; color: {C['text']};
    border: 1px solid {C['line_strong']}; border-radius: 6px; padding: 4px 8px;
}}
QTableWidget {{
    background: {C['surface']}; alternate-background-color: {C['bg_raised']};
    gridline-color: {C['line']}; border: 1px solid {C['line']}; border-radius: 8px;
}}
QHeaderView::section {{
    background: {C['bg_raised']}; color: {C['muted']};
    padding: 5px 8px; border: none; border-bottom: 1px solid {C['line_strong']};
}}
QPlainTextEdit {{
    background: #10121c; color: #d8dce8; border: 1px solid {C['line']};
    border-radius: 8px; font-family: "JetBrains Mono", Menlo, Consolas, monospace; font-size: 12px;
}}
QProgressBar {{
    background: {C['surface']}; border: 1px solid {C['line']};
    border-radius: 6px; text-align: center; height: 18px;
}}
QProgressBar::chunk {{ background: {C['accent']}; border-radius: 5px; }}
"""


def label(text: str = "", obj: str = "") -> QtWidgets.QLabel:
    w = QtWidgets.QLabel(text)
    if obj:
        w.setObjectName(obj)
    return w


def button(text: str, kind: str = "", tip: str = "") -> QtWidgets.QPushButton:
    b = QtWidgets.QPushButton(text)
    if kind:
        b.setProperty("kind", kind)
    if tip:
        b.setToolTip(tip)
    return b


def chip(text: str, state: str = "") -> QtWidgets.QLabel:
    c = QtWidgets.QLabel(text)
    c.setObjectName("chip")
    if state:
        c.setProperty("state", state)
    return c


def set_chip(c: QtWidgets.QLabel, text: str, state: str = "") -> None:
    c.setText(text)
    if c.property("state") != state:
        c.setProperty("state", state)
        c.style().unpolish(c)
        c.style().polish(c)


class Card(QtWidgets.QFrame):
    def __init__(self, title: str, subtitle: str = "", parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.lay = QtWidgets.QVBoxLayout(self)
        self.lay.setContentsMargins(16, 14, 16, 14)
        self.lay.setSpacing(10)
        hdr = QtWidgets.QHBoxLayout()
        hdr.addWidget(label(title, "cardTitle"))
        if subtitle:
            hdr.addSpacing(8)
            hdr.addWidget(label(subtitle, "subtle"))
        hdr.addStretch(1)
        self.lay.addLayout(hdr)


# ---------------------------------------------------------------------------
#  Quaternion helpers (TriSense board -Y = nose, +X = fin 1)
# ---------------------------------------------------------------------------
BODY_NOSE = (0.0, -1.0, 0.0)
BODY_FIN1 = (1.0, 0.0, 0.0)
BODY_SIDE = (0.0, 0.0, 1.0)


def quat_matrix(w: float, x: float, y: float, z: float):
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
        (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
        (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
    )


def rotate(R, v):
    return (
        R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
        R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
        R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2],
    )


def airframe(a: float, b: float, c: float):
    return tuple(a * BODY_FIN1[i] + b * BODY_SIDE[i] + c * BODY_NOSE[i] for i in range(3))


def attitude_summary(w: float, x: float, y: float, z: float) -> dict:
    R = quat_matrix(w, x, y, z)
    nose = rotate(R, BODY_NOSE)
    bx = rotate(R, BODY_FIN1)
    nz = max(-1.0, min(1.0, nose[2]))
    tilt = math.degrees(math.acos(abs(nz)))
    top = nose if nz >= 0 else (-nose[0], -nose[1], -nose[2])
    tilt_az = math.degrees(math.atan2(top[0], top[1])) % 360.0
    roll = math.degrees(math.atan2(bx[0], bx[1])) % 360.0
    return {
        "tilt": tilt, "tilt_az": tilt_az, "nose_up": nz >= 0,
        "roll": roll, "pitch": math.degrees(math.asin(nz)), "nose": nose,
    }


def pad_quaternion(tilt_rad: float, tilt_az_rad: float, roll_rad: float = 0.0):
    def qmul(a, b):
        aw, ax, ay, az = a
        bw, bx, by, bz = b
        return (
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        )
    mount = (math.cos(math.radians(-45.0)), math.sin(math.radians(-45.0)), 0.0, 0.0)
    roll = (math.cos(roll_rad / 2), 0.0, 0.0, math.sin(roll_rad / 2))
    ax, ay = -math.cos(tilt_az_rad), math.sin(tilt_az_rad)
    s = math.sin(tilt_rad / 2)
    tilt = (math.cos(tilt_rad / 2), ax * s, ay * s, 0.0)
    return qmul(tilt, qmul(roll, mount))


# ---------------------------------------------------------------------------
#  3-D RocketView widget
# ---------------------------------------------------------------------------
class RocketView(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(210, 230)
        self._q = pad_quaternion(0.0, 0.0, 0.0)
        self._valid = False
        self._deployed = False
        self._tvc = (0.0, 0.0)
        self._tvc_active = False
        self._cam_az = math.radians(150.0)
        self._cam_el = math.radians(18.0)

    def set_state(self, q, valid: bool = True, deployed: bool = False,
                  tvc: tuple[float, float] = (0.0, 0.0), tvc_active: bool = False):
        self._q = tuple(q)
        self._valid = valid
        self._deployed = deployed
        self._tvc = (float(tvc[0]), float(tvc[1]))
        self._tvc_active = bool(tvc_active)
        self.update()

    def _project(self, p, cx, cy, scale):
        ca, sa = math.cos(self._cam_az), math.sin(self._cam_az)
        ce, se = math.cos(self._cam_el), math.sin(self._cam_el)
        x, y, z = p
        rx = x * ca - y * sa
        ry = x * sa + y * ca
        rz = z * ce - ry * se
        depth = ry * ce + z * se
        persp = 4.2 / max(1.0, 4.2 - depth * 0.35)
        return QtCore.QPointF(cx + rx * scale * persp, cy - rz * scale * persp)

    def paintEvent(self, _ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QtGui.QColor("#10141c"))
        cx, cy = w * 0.5, h * 0.56
        scale = min(w, h) * 0.27

        # Ground grid
        p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 22), 1))
        for k in (-1.2, -0.6, 0.0, 0.6, 1.2):
            p.drawLine(self._project((k, -1.2, -0.9), cx, cy, scale),
                       self._project((k, 1.2, -0.9), cx, cy, scale))
            p.drawLine(self._project((-1.2, k, -0.9), cx, cy, scale),
                       self._project((1.2, k, -0.9), cx, cy, scale))

        # Compass letters
        p.setPen(QtGui.QColor("#75798c"))
        for txt, pt in (("N", (0, 1.4, -0.9)), ("S", (0, -1.4, -0.9)),
                        ("E", (1.4, 0, -0.9)), ("W", (-1.4, 0, -0.9))):
            q = self._project(pt, cx, cy, scale)
            p.drawText(QtCore.QRectF(q.x() - 10, q.y() - 8, 20, 16), Qt.AlignmentFlag.AlignCenter, txt)

        R = quat_matrix(*self._q)

        def b2p(a, b, c):
            return self._project(rotate(R, airframe(a, b, c)), cx, cy, scale)

        # Rocket body rings
        rad = 0.14
        ring_z = (-0.85, 0.55)
        rings = []
        for zc in ring_z:
            pts = []
            for i in range(12):
                ang = i * (2 * math.pi / 12)
                pts.append(b2p(rad * math.cos(ang), rad * math.sin(ang), zc))
            rings.append(pts)

        body_col = QtGui.QColor("#e9e9ed" if self._valid else "#75798c")
        p.setPen(QtGui.QPen(body_col, 1.5))
        for rpts in rings:
            p.drawPolygon(QtGui.QPolygonF(rpts))
        for i in range(0, 12, 3):
            p.drawLine(rings[0][i], rings[1][i])

        # Nosecone (accent amber)
        tip = b2p(0.0, 0.0, 1.05)
        p.setPen(QtGui.QPen(QtGui.QColor("#f5a51c"), 2.0))
        for i in range(0, 12, 2):
            p.drawLine(rings[1][i], tip)

        # 4 Fins
        for fi in range(4):
            ang = fi * math.pi * 0.5
            ca, sa = math.cos(ang), math.sin(ang)
            f0 = b2p(rad * ca, rad * sa, -0.45)
            f1 = b2p((rad + 0.30) * ca, (rad + 0.30) * sa, -0.82)
            f2 = b2p((rad + 0.30) * ca, (rad + 0.30) * sa, -0.95)
            f3 = b2p(rad * ca, rad * sa, -0.85)
            col = QtGui.QColor("#5dd39e") if fi == 0 else QtGui.QColor("#8c95ad")
            p.setPen(QtGui.QPen(col, 1.8 if fi == 0 else 1.2))
            p.drawPolygon(QtGui.QPolygonF([f0, f1, f2, f3]))

        # TVC gimballed nozzle & thrust vector visual
        tx, ty = self._tvc
        if self._tvc_active or abs(tx) > 0.1 or abs(ty) > 0.1:
            # Visual exaggeration x2.5 so 5-deg gimbal tilt is immediately legible
            dx = math.sin(math.radians(tx * 2.5))
            dy = math.sin(math.radians(ty * 2.5))
            noz_top = b2p(0.0, 0.0, -0.85)
            noz_end = b2p(dx * 0.32, dy * 0.32, -1.12)
            p.setPen(QtGui.QPen(QtGui.QColor("#f5a51c"), 3.0))
            p.drawLine(noz_top, noz_end)
            if self._tvc_active:
                plume_end = b2p(dx * 0.72, dy * 0.72, -1.48)
                p.setPen(QtGui.QPen(QtGui.QColor("#ff6b35"), 2.4))
                p.drawLine(noz_end, plume_end)

        # Parachute canopy visual when deployed
        if self._deployed:
            p.setPen(QtGui.QPen(QtGui.QColor("#4dd2ff"), 1.6))
            c_top = self._project((0.0, 0.0, 1.55), cx, cy, scale)
            canopy = []
            for i in range(8):
                ang = i * (2 * math.pi / 8)
                pt = self._project((0.45 * math.cos(ang), 0.45 * math.sin(ang), 1.25), cx, cy, scale)
                canopy.append(pt)
                p.drawLine(tip, pt)
                p.drawLine(pt, c_top)
            p.drawPolygon(QtGui.QPolygonF(canopy))

        att = attitude_summary(*self._q)
        p.setPen(QtGui.QColor("#b2b6ca"))
        p.drawText(10, 20, f"Náklon {att['tilt']:.1f}°  Roll {att['roll']:.0f}°")
        if self._tvc_active or abs(tx) > 0.1 or abs(ty) > 0.1:
            p.setPen(QtGui.QColor("#f5a51c"))
            p.drawText(10, 38, f"TVC X {tx:+.1f}°  Y {ty:+.1f}°")
        if self._deployed:
            p.setPen(QtGui.QColor("#4dd2ff"))
            p.drawText(10, h - 10, "PADÁK VYPUŠTĚN")


# ---------------------------------------------------------------------------
#  TiltBubble
# ---------------------------------------------------------------------------
class TiltBubble(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(130, 130)
        self._tilt = 0.0
        self._az = 0.0

    def set_tilt(self, tilt_deg: float, az_deg: float):
        self._tilt = tilt_deg
        self._az = az_deg
        self.update()

    def paintEvent(self, _ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        r = min(w, h) * 0.42
        cx, cy = w * 0.5, h * 0.5
        p.fillRect(self.rect(), QtGui.QColor("#10141c"))
        for frac, deg in ((1.0, 45), (0.66, 30), (0.33, 15)):
            p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 35), 1))
            p.drawEllipse(QtCore.QPointF(cx, cy), r * frac, r * frac)
        p.drawLine(QtCore.QPointF(cx - r, cy), QtCore.QPointF(cx + r, cy))
        p.drawLine(QtCore.QPointF(cx, cy - r), QtCore.QPointF(cx, cy + r))

        rad = min(1.0, self._tilt / 45.0) * r
        ar = math.radians(self._az)
        bx = cx + rad * math.sin(ar)
        by = cy - rad * math.cos(ar)
        col = "#5dd39e" if self._tilt < 15 else ("#f5a51c" if self._tilt < 35 else "#f2777a")
        p.setBrush(QtGui.QColor(col))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(QtCore.QPointF(bx, by), 6, 6)
        p.setPen(QtGui.QColor("#e9e9ed"))
        p.drawText(6, h - 6, f"{self._tilt:.1f}°")


# ---------------------------------------------------------------------------
#  PadMap (2D ENU position relative to launch pad)
# ---------------------------------------------------------------------------
class PadMap(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(180, 180)
        self._trail = deque(maxlen=600)
        self._pos = (0.0, 0.0)

    def clear(self):
        self._trail.clear()
        self._pos = (0.0, 0.0)
        self.update()

    def push(self, px: float, py: float):
        self._pos = (px, py)
        self._trail.append((px, py))
        self.update()

    def paintEvent(self, _ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QtGui.QColor("#10141c"))
        cx, cy = w * 0.5, h * 0.5
        rad = min(w, h) * 0.42
        max_r = max(20.0, max((math.hypot(x, y) for x, y in self._trail), default=20.0) * 1.15)
        scale = rad / max_r

        p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 28), 1))
        for f in (0.5, 1.0):
            p.drawEllipse(QtCore.QPointF(cx, cy), rad * f, rad * f)
        p.drawLine(QtCore.QPointF(cx - rad, cy), QtCore.QPointF(cx + rad, cy))
        p.drawLine(QtCore.QPointF(cx, cy - rad), QtCore.QPointF(cx, cy + rad))

        # Trail
        if len(self._trail) > 1:
            p.setPen(QtGui.QPen(QtGui.QColor("#4dd2ff"), 1.6))
            pts = [QtCore.QPointF(cx + x * scale, cy - y * scale) for x, y in self._trail]
            p.drawPolyline(QtGui.QPolygonF(pts))

        # Current dot
        px, py = self._pos
        p.setBrush(QtGui.QColor("#f5a51c"))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(QtCore.QPointF(cx + px * scale, cy - py * scale), 5, 5)
        p.setPen(QtGui.QColor("#b2b6ca"))
        p.drawText(8, 18, f"Rampa ±{max_r:.0f} m")
        p.drawText(8, h - 8, f"E {px:+.1f} m  N {py:+.1f} m")


# ---------------------------------------------------------------------------
#  StripChart
# ---------------------------------------------------------------------------
class StripChart(QtWidgets.QWidget):
    COLORS = ("#f5a51c", "#4dd2ff", "#5dd39e", "#f2777a", "#c084fc")

    def __init__(self, title: str, names: list[str], unit: str = "", maxlen: int = 300, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(145)
        self.title = title
        self.names = list(names)
        self.unit = unit
        self._t = deque(maxlen=maxlen)
        self._ys = [deque(maxlen=maxlen) for _ in names]

    def clear(self):
        self._t.clear()
        for y in self._ys:
            y.clear()
        self.update()

    def push(self, t: float, values):
        self._t.append(t)
        for q, v in zip(self._ys, values):
            q.append(float(v))
        self.update()

    def set_series(self, ts: list[float], ys: list[list[float]]):
        self._t = deque(ts)
        self._ys = [deque(col) for col in ys]
        self.update()

    def paintEvent(self, _ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QtGui.QColor("#10141c"))
        p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 25), 1))
        p.drawRect(0, 0, w - 1, h - 1)

        pad_l, pad_r, pad_t, pad_b = 50, 12, 24, 18
        pw, ph = max(10, w - pad_l - pad_r), max(10, h - pad_t - pad_b)

        # Header & legend
        p.setPen(QtGui.QColor("#e9e9ed"))
        p.drawText(8, 16, f"{self.title} [{self.unit}]" if self.unit else self.title)
        lx = w - 10
        for idx in range(len(self.names) - 1, -1, -1):
            col = self.COLORS[idx % len(self.COLORS)]
            val = f" {self._ys[idx][-1]:.1f}" if self._ys[idx] else ""
            txt = f"{self.names[idx]}{val}"
            tw = p.fontMetrics().horizontalAdvance(txt)
            lx -= tw + 12
            p.setPen(QtGui.QColor(col))
            p.drawText(lx, 16, txt)

        if len(self._t) < 2:
            return

        t0, t1 = self._t[0], self._t[-1]
        dt = max(1e-3, t1 - t0)
        vals = [v for col in self._ys for v in col if math.isfinite(v)]
        if not vals:
            return
        ymin, ymax = min(vals), max(vals)
        if ymax - ymin < 1e-3:
            ymin -= 1.0
            ymax += 1.0
        else:
            m = 0.1 * (ymax - ymin)
            ymin -= m
            ymax += m

        # Horizontal grid
        p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 20), 1))
        for k in range(3):
            y = pad_t + ph * (k / 2.0)
            p.drawLine(pad_l, int(y), pad_l + pw, int(y))
            v = ymax - (ymax - ymin) * (k / 2.0)
            p.setPen(QtGui.QColor("#75798c"))
            p.drawText(4, int(y) + 4, f"{v:.1f}")
            p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 20), 1))

        # Curves
        ts = list(self._t)
        for idx, col in enumerate(self._ys):
            if len(col) < 2:
                continue
            p.setPen(QtGui.QPen(QtGui.QColor(self.COLORS[idx % len(self.COLORS)]), 1.7))
            pts = [
                QtCore.QPointF(
                    pad_l + ((ts[i] - t0) / dt) * pw,
                    pad_t + (1.0 - (col[i] - ymin) / (ymax - ymin)) * ph,
                )
                for i in range(min(len(ts), len(col)))
                if math.isfinite(col[i])
            ]
            if len(pts) >= 2:
                p.drawPolyline(QtGui.QPolygonF(pts))
