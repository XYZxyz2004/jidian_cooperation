"""工业数字指标卡与交互式虚拟姿态摇杆组件。"""
from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget

from ...config import FONT_MONO, ThemeColors as TC


class TelemetryCard(QFrame):
    """紧凑型工业仪表读数卡片。"""

    def __init__(self, title: str, unit: str, accent_hex: str = TC.PRIMARY, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(58)
        self.setStyleSheet(
            f"""
            TelemetryCard {{
                background-color: {TC.PANEL};
                border: 1px solid {TC.BORDER};
                border-left: 3px solid {accent_hex};
                border-radius: 6px;
            }}
            """
        )
        lay = QVBoxLayout(self)
        lay.setContentsMargins(9, 5, 9, 5)
        lay.setSpacing(2)

        top = QHBoxLayout()
        self.lbl_title = QLabel(title)
        self.lbl_title.setStyleSheet(f"color: {TC.TEXT_MUTED}; font-size: 11px; font-weight: 600;")
        self.lbl_unit = QLabel(unit)
        self.lbl_unit.setStyleSheet(f"color: {TC.TEXT_MUTED}; font-size: 10px;")
        top.addWidget(self.lbl_title)
        top.addStretch(1)
        top.addWidget(self.lbl_unit)

        self.lbl_val = QLabel("0.00")
        self.lbl_val.setFont(QFont(FONT_MONO, 14, QFont.Bold))
        self.lbl_val.setStyleSheet(f"color: {TC.TEXT};")

        lay.addLayout(top)
        lay.addWidget(self.lbl_val)

    def set_value(self, text: str) -> None:
        if self.lbl_val.text() != text:
            self.lbl_val.setText(text)


class VirtualTiltPad(QWidget):
    """交互式二维虚拟姿态倾角触控盘（无传感器硬件时用鼠标拖拽实时产生 Roll/Pitch）。"""

    attitude_dragged = Signal(float, float)  # (roll_deg, pitch_deg)

    def __init__(self, max_angle: float = 35.0, parent=None) -> None:
        super().__init__(parent)
        self.max_angle = max_angle
        self.roll = 0.0
        self.pitch = 0.0
        self.spring_return = True
        self._dragging = False
        self.setMinimumSize(150, 150)
        self.setMaximumHeight(168)
        self.setCursor(Qt.CrossCursor)

    def set_spring_return(self, enabled: bool) -> None:
        self.spring_return = enabled
        if enabled and not self._dragging:
            self.reset_center()

    def reset_center(self) -> None:
        self.roll = 0.0
        self.pitch = 0.0
        self.attitude_dragged.emit(0.0, 0.0)
        self.update()

    def _update_from_pos(self, pos: QPointF) -> None:
        rect = QRectF(self.rect()).adjusted(2, 20, -2, -4)
        c = rect.center()
        radius = min(rect.width(), rect.height()) * 0.45
        if radius < 5:
            return
        dx = (pos.x() - c.x()) / radius
        dy = -(pos.y() - c.y()) / radius
        mag = math.hypot(dx, dy)
        if mag > 1.0:
            dx /= mag
            dy /= mag
        self.roll = dx * self.max_angle
        self.pitch = dy * self.max_angle
        self.attitude_dragged.emit(self.roll, self.pitch)
        self.update()

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton:
            self._dragging = True
            self._update_from_pos(event.position())

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._dragging:
            self._update_from_pos(event.position())

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton:
            self._dragging = False
            if self.spring_return:
                self.reset_center()

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        rect = QRectF(self.rect()).adjusted(2, 2, -2, -2)
        p.setBrush(QColor("#0e141d"))
        p.setPen(QPen(QColor(TC.BORDER), 1))
        p.drawRoundedRect(rect, 6, 6)

        # 顶部 18px 独立标题条，避免与 35° 外圈重叠
        p.setFont(QFont(FONT_MONO, 8))
        p.setPen(QColor(TC.TEXT_MUTED))
        p.drawText(
            rect.adjusted(6, 3, -6, -3),
            Qt.AlignLeft | Qt.AlignTop,
            f"虚拟倾角盘 R:{self.roll:+.1f}° P:{self.pitch:+.1f}°",
        )

        dial = rect.adjusted(4, 20, -4, -4)
        c = dial.center()
        r_max = min(dial.width(), dial.height()) * 0.45
        # 绘制 3° 死区圈、10° 精细圈、20° 中速圈、35° 外圈
        for deg, col_hex, style in [
            (3.0, "#495057", Qt.DotLine),
            (10.0, "#1c7ed6", Qt.DashLine),
            (20.0, "#12b886", Qt.DashLine),
            (self.max_angle, "#3b4b63", Qt.SolidLine),
        ]:
            rr = r_max * (deg / self.max_angle)
            p.setPen(QPen(QColor(col_hex), 1.0, style))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(c, rr, rr)

        p.setPen(QPen(QColor("#263345"), 1))
        p.drawLine(QPointF(c.x() - r_max, c.y()), QPointF(c.x() + r_max, c.y()))
        p.drawLine(QPointF(c.x(), c.y() - r_max), QPointF(c.x(), c.y() + r_max))

        kx = c.x() + (self.roll / self.max_angle) * r_max
        ky = c.y() - (self.pitch / self.max_angle) * r_max
        knob = QPointF(kx, ky)
        p.setPen(QPen(QColor(TC.PRIMARY), 2.0))
        p.drawLine(c, knob)
        p.setBrush(QColor(TC.PRIMARY))
        p.setPen(QPen(QColor("#ffffff"), 1.2))
        p.drawEllipse(knob, 5.5, 5.5)
        p.end()
