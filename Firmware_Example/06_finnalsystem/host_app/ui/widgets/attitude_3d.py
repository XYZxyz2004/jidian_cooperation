"""BWT901CL 传感器三维实时姿态模型可视化组件（纯 QPainter 四元数三维变换与深度排序着色）。

严格对应官方规格书壳体坐标轴定义：
- X 轴：沿正面朝前/上（表耳方向）
- Y 轴：沿正面朝左（背离右侧 Type-C USB 口）
- Z 轴：垂直壳体正面朝上（构成右手系）
"""
from __future__ import annotations

import math
from typing import Sequence

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QLinearGradient, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from ...config import FONT_MONO, ThemeColors as TC
from ...protocol.bwt901cl import quat_rotate_vec


def _normalize3(v: tuple[float, float, float]) -> tuple[float, float, float]:
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
    return (v[0] / n, v[1] / n, v[2] / n)


def _cross3(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot3(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


class Bwt901cl3DWidget(QWidget):
    """实时三维姿态仪：渲染 BWT901CL 外壳、安装耳、右侧 Type-C 接口、机体轴与速度矢量。"""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(270, 230)
        self.quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.battery_v = 3.70
        self.temp_c = 25.0
        self.rate_hz = 0.0
        self.zero_calibrated = False
        self.connected = False
        self.velocity_vec = (0.0, 0.0)

        self._cam_dir = _normalize3((0.92, -1.18, 0.78))
        self._cam_right = _normalize3(_cross3((0.0, 0.0, 1.0), self._cam_dir))
        self._cam_up = _cross3(self._cam_dir, self._cam_right)

    def update_state(
        self,
        quat: Sequence[float],
        roll: float,
        pitch: float,
        yaw: float,
        vx: float = 0.0,
        vy: float = 0.0,
        battery_v: float = 3.70,
        temp_c: float = 25.0,
        rate_hz: float = 0.0,
        zero_calibrated: bool = False,
        connected: bool = True,
    ) -> None:
        self.quat = (float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]))
        self.roll, self.pitch, self.yaw = roll, pitch, yaw
        self.velocity_vec = (vx, vy)
        self.battery_v = battery_v
        self.temp_c = temp_c
        self.rate_hz = rate_hz
        self.zero_calibrated = zero_calibrated
        self.connected = connected
        self.update()

    def _project(self, pt3: tuple[float, float, float], center: QPointF, scale: float) -> tuple[QPointF, float]:
        world = quat_rotate_vec(self.quat, pt3)
        sx = _dot3(world, self._cam_right) * scale + center.x()
        sy = -_dot3(world, self._cam_up) * scale + center.y()
        depth = _dot3(world, self._cam_dir)
        return QPointF(sx, sy), depth

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        rect = QRectF(self.rect()).adjusted(1, 1, -1, -1)

        grad = QLinearGradient(rect.topLeft(), rect.bottomRight())
        grad.setColorAt(0.0, QColor("#141c28"))
        grad.setColorAt(1.0, QColor("#0b1017"))
        p.fillRect(rect, grad)
        p.setPen(QPen(QColor(TC.BORDER), 1))
        p.drawRoundedRect(rect, 7, 7)

        center = QPointF(rect.center().x(), rect.center().y() + 4.0)
        scale = min(rect.width(), max(120.0, rect.height() - 48.0)) * 0.26

        p.save()
        p.setClipRect(rect.adjusted(2, 22, -2, -22))
        # 地平面罗盘椭圆参考环
        p.setPen(QPen(QColor("#233246"), 1.0, Qt.DashLine))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(center, scale * 1.38, scale * 0.46)

        self._draw_body_axes(p, center, scale * 1.28)
        self._draw_sensor_casing(p, center, scale)
        p.restore()
        self._draw_hud(p, rect)
        p.end()

    def _draw_body_axes(self, p: QPainter, center: QPointF, axis_len: float) -> None:
        p.setFont(QFont(FONT_MONO, 8, QFont.Bold))
        for vec, hex_col, label in [
            ((1.0, 0.0, 0.0), TC.ROLL, "+X(前)"),
            ((0.0, 1.0, 0.0), TC.PITCH, "+Y(左)"),
            ((0.0, 0.0, 1.0), TC.YAW, "+Z(上)"),
        ]:
            tip, _ = self._project(vec, center, axis_len)
            c = QColor(hex_col)
            p.setPen(QPen(c, 1.6))
            p.drawLine(center, tip)
            p.drawText(tip + QPointF(3, -2), label)

    def _draw_sensor_casing(self, p: QPainter, center: QPointF, scale: float) -> None:
        # BWT901CL 物理比例 51.5 × 36.1 × 15 mm -> 归一化半尺寸
        hx, hy, hz = 0.78, 0.55, 0.20
        verts = [
            (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
            (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
        ]
        faces = [
            ((0, 1, 2, 3), (0.0, 0.0, 1.0), "#1f5ca8"),
            ((7, 6, 5, 4), (0.0, 0.0, -1.0), "#122a47"),
            ((0, 4, 5, 1), (0.0, -1.0, 0.0), "#1b467a"),  # 右侧面（-Y，带 Type-C 接口）
            ((2, 6, 7, 3), (0.0, 1.0, 0.0), "#173c68"),
            ((1, 5, 6, 2), (1.0, 0.0, 0.0), "#1a4273"),
            ((3, 7, 4, 0), (-1.0, 0.0, 0.0), "#15365e"),
        ]
        light = _normalize3((0.35, -0.55, 0.88))
        proj = [self._project(v, center, scale) for v in verts]

        draw_list = []
        for idxs, normal, base_hex in faces:
            avg_depth = sum(proj[i][1] for i in idxs) * 0.25
            nw = quat_rotate_vec(self.quat, normal)
            intensity = max(0.32, min(1.0, 0.42 + 0.58 * max(0.0, _dot3(nw, light))))
            col = QColor(base_hex)
            shaded = QColor.fromHsvF(
                col.hueF(),
                col.saturationF(),
                min(1.0, col.valueF() * intensity),
            )
            draw_list.append((avg_depth, [proj[i][0] for i in idxs], shaded))
        draw_list.sort(key=lambda item: item[0])

        for _, poly_pts, col in draw_list:
            p.setBrush(col)
            p.setPen(QPen(col.lighter(135), 1.1))
            p.drawPolygon(QPolygonF(poly_pts))

        # 顶面 WIT 标识面板与朝向箭头（+X）
        label_plate = [
            (-0.42, -0.30, hz + 0.01),
            (0.25, -0.30, hz + 0.01),
            (0.25, 0.30, hz + 0.01),
            (-0.42, 0.30, hz + 0.01),
        ]
        p.setBrush(QColor("#0e1926"))
        p.setPen(QPen(QColor("#4d7ab0"), 1.0))
        p.drawPolygon(QPolygonF([self._project(v, center, scale)[0] for v in label_plate]))

        arrow = [
            (0.66, 0.0, hz + 0.015),
            (0.36, -0.15, hz + 0.015),
            (0.36, 0.15, hz + 0.015),
        ]
        p.setBrush(QColor(TC.WARNING))
        p.setPen(QPen(QColor("#ffe066"), 1.0))
        p.drawPolygon(QPolygonF([self._project(v, center, scale)[0] for v in arrow]))

        # 右侧（-Y 面）Type-C 接口示意块
        usb_port = [
            (-0.14, -hy - 0.01, 0.05),
            (0.14, -hy - 0.01, 0.05),
            (0.14, -hy - 0.01, -0.05),
            (-0.14, -hy - 0.01, -0.05),
        ]
        p.setBrush(QColor("#adb5bd"))
        p.setPen(QPen(QColor("#dee2e6"), 0.9))
        p.drawPolygon(QPolygonF([self._project(v, center, scale)[0] for v in usb_port]))

        # 合成运动速度方向矢量
        vx, vy = self.velocity_vec
        spd = math.hypot(vx, vy)
        if spd > 0.4:
            gain = min(1.25, 0.45 + spd / 60.0 * 0.8) / spd
            p0, _ = self._project((0.0, 0.0, hz + 0.04), center, scale)
            # 画布 X 对应 Roll，画布 Y 对应 Pitch
            p1, _ = self._project((vy * gain, -vx * gain, hz + 0.04), center, scale)
            p.setPen(QPen(QColor(TC.SUCCESS), 2.4, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(p0, p1)

    def _draw_hud(self, p: QPainter, rect: QRectF) -> None:
        p.setFont(QFont(FONT_MONO, 8))
        badge = "● 在线" if self.connected else "○ 待连接"
        col = TC.SUCCESS if self.connected else TC.TEXT_MUTED
        p.setPen(QColor(col))
        p.drawText(rect.adjusted(10, 7, -10, 0), Qt.AlignLeft | Qt.AlignTop, f"{badge} {self.rate_hz:.0f}Hz")

        zero_txt = "软归零" if self.zero_calibrated else "绝对角"
        p.setPen(QColor(TC.CYAN if self.zero_calibrated else TC.TEXT_MUTED))
        p.drawText(
            rect.adjusted(10, 7, -10, 0),
            Qt.AlignRight | Qt.AlignTop,
            f"[{zero_txt}] {self.battery_v:.2f}V {self.temp_c:.1f}℃",
        )

        p.setPen(QColor(TC.TEXT))
        p.drawText(
            rect.adjusted(10, 0, -10, -7),
            Qt.AlignLeft | Qt.AlignBottom,
            f"R:{self.roll:+6.2f}°  P:{self.pitch:+6.2f}°  Y:{self.yaw:+6.2f}°",
        )
