"""Shared widgets: card, angle gauge, logo, status dot."""
from __future__ import annotations

import math

from PySide6.QtCore import Qt, QRectF, QPointF
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPainterPath, QBrush, QLinearGradient
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget, QSizePolicy

from . import theme as T


class Card(QFrame):
    def __init__(self, title: str = "", icon: str = "", parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.lay = QVBoxLayout(self)
        self.lay.setContentsMargins(20, 16, 20, 16)
        self.lay.setSpacing(10)
        self.header = QHBoxLayout()
        self.header.setSpacing(10)
        if title:
            if icon:
                ic = QLabel(icon)
                ic.setStyleSheet(f"color:{T.ACCENT2}; font-size:20px;")
                self.header.addWidget(ic)
            self.title = QLabel(title)
            self.title.setObjectName("cardTitle")
            self.header.addWidget(self.title)
            self.header.addStretch(1)
            self.lay.addLayout(self.header)


class Dot(QWidget):
    def __init__(self, color: str = T.MUTED, d: int = 12, parent=None):
        super().__init__(parent)
        self.color = QColor(color)
        self.setFixedSize(d, d)

    def set_color(self, c: str) -> None:
        self.color = QColor(c)
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen)
        p.setBrush(self.color)
        p.drawEllipse(self.rect().adjusted(1, 1, -1, -1))


class Logo(QWidget):
    """Stylised 'D' logo with speed lines (drawn with QPainter, no external image)."""

    def __init__(self, size: int = 44, color: str = T.ACCENT2, parent=None):
        super().__init__(parent)
        self.c = QColor(color)
        self.setFixedSize(int(size * 1.5), size)

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        grad = QLinearGradient(0, 0, w, h)
        grad.setColorAt(0, QColor("#6fb1ff"))
        grad.setColorAt(1, self.c)
        pen = QPen(QBrush(grad), h * 0.16, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        p.setPen(pen)
        x0 = w * 0.40
        path = QPainterPath()
        path.moveTo(x0, h * 0.15)
        path.lineTo(w * 0.62, h * 0.15)
        path.arcTo(QRectF(w * 0.40, h * 0.15, w * 0.52, h * 0.70), 90, -180)
        path.lineTo(x0 - w * 0.06, h * 0.85)
        path.closeSubpath()
        p.drawPath(path)
        for i, (yy, ln) in enumerate(((0.32, 0.30), (0.50, 0.38), (0.68, 0.26))):
            p.setPen(QPen(QBrush(grad), h * 0.09, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(QPointF(x0 - w * ln, h * yy), QPointF(x0 - w * 0.06, h * yy))


class Gauge(QWidget):
    """Angle gauge: 270 deg arc, shows the angle wrapped to 0..360 + turn count."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.value = 0.0
        self.target = None
        self.setMinimumSize(260, 230)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_value(self, deg: float, target: float | None = None) -> None:
        self.value = deg
        self.target = target
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        side = min(w, h * 1.15)
        r = side * 0.42
        cx, cy = w / 2, h * 0.55
        rect = QRectF(cx - r, cy - r, 2 * r, 2 * r)
        start, span = 225.0, -270.0
        thick = max(10.0, r * 0.14)

        # faint outer ring
        p.setPen(QPen(QColor("#18243b"), 2))
        p.drawArc(rect.adjusted(-thick, -thick, thick, thick), int(start * 16), int(span * 16))
        # background arc
        p.setPen(QPen(QColor("#1b2840"), thick, Qt.SolidLine, Qt.RoundCap))
        p.drawArc(rect, int(start * 16), int(span * 16))

        wrapped = self.value % 360.0
        frac = wrapped / 360.0
        grad = QLinearGradient(rect.topLeft(), rect.topRight())
        grad.setColorAt(0, QColor("#2563eb"))
        grad.setColorAt(1, QColor("#4c93ff"))
        p.setPen(QPen(QBrush(grad), thick, Qt.SolidLine, Qt.RoundCap))
        if frac > 0.002:
            p.drawArc(rect, int(start * 16), int(span * frac * 16))

        # tick marks
        p.setPen(QPen(QColor("#3a4a68"), 2))
        for i in range(13):
            a = math.radians(start + span * i / 12)
            r1, r2 = r - thick * 1.1, r - thick * (1.6 if i % 3 == 0 else 1.35)
            p.drawLine(QPointF(cx + r1 * math.cos(a), cy - r1 * math.sin(a)),
                       QPointF(cx + r2 * math.cos(a), cy - r2 * math.sin(a)))

        # target
        if self.target is not None:
            a = math.radians(start + span * ((self.target % 360.0) / 360.0))
            p.setPen(QPen(QColor(T.ORANGE), 3, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(QPointF(cx + (r + thick * 0.8) * math.cos(a), cy - (r + thick * 0.8) * math.sin(a)),
                       QPointF(cx + (r - thick * 0.8) * math.cos(a), cy - (r - thick * 0.8) * math.sin(a)))

        # knob
        a = math.radians(start + span * frac)
        kx, ky = cx + r * math.cos(a), cy - r * math.sin(a)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(76, 147, 255, 70))
        p.drawEllipse(QPointF(kx, ky), thick * 0.95, thick * 0.95)
        p.setBrush(QColor("#e8f0ff"))
        p.drawEllipse(QPointF(kx, ky), thick * 0.55, thick * 0.55)

        # text
        p.setPen(QColor(T.TEXT))
        f = QFont(self.font())
        f.setPixelSize(int(r * 0.42))
        f.setWeight(QFont.DemiBold)
        p.setFont(f)
        p.drawText(QRectF(cx - r, cy - r * 0.42, 2 * r, r * 0.55), Qt.AlignCenter, f"{wrapped:.1f}°")
        f.setPixelSize(int(r * 0.13))
        f.setWeight(QFont.Normal)
        p.setFont(f)
        p.setPen(QColor(T.MUTED))
        p.drawText(QRectF(cx - r, cy + r * 0.14, 2 * r, r * 0.2), Qt.AlignCenter, "Position")
        turns = math.floor(self.value / 360.0)
        f.setPixelSize(max(11, int(r * 0.075)))
        p.setFont(f)
        p.setPen(QColor("#6b7b98"))
        p.drawText(QRectF(cx - r * 0.6, cy + r * 0.36, 1.2 * r, r * 0.16), Qt.AlignCenter,
                   f"turns {turns:+d}  ·  total {self.value:.2f}°")


class StatCard(Card):
    def __init__(self, title: str, icon: str, unit: str, icon_color: str):
        super().__init__()
        top = QHBoxLayout()
        ic = QLabel(icon)
        ic.setStyleSheet(f"color:{icon_color}; font-size:24px;")
        t = QLabel(title)
        t.setObjectName("muted")
        t.setStyleSheet("font-size:16px;")
        top.addWidget(ic)
        top.addWidget(t)
        top.addStretch(1)
        self.lay.addLayout(top)
        row = QHBoxLayout()
        row.addStretch(1)
        self.value = QLabel("—")
        self.value.setObjectName("bigValue")
        self.unit = QLabel(unit)
        self.unit.setObjectName("unit")
        row.addWidget(self.value, 0, Qt.AlignBottom)
        row.addSpacing(8)
        row.addWidget(self.unit, 0, Qt.AlignBottom)
        row.addStretch(1)
        self.lay.addLayout(row)

    def set(self, text: str) -> None:
        self.value.setText(text)
