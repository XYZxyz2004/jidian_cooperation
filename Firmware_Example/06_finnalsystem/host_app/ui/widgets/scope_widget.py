"""纯 PySide6 (QPainter + NumPy) 双通道高帧率实时波形示波器。

布局优化：
- 每个通道独立划分顶部 18px 图例栏与下方绘图区，彻底杜绝波形曲线与图例文字重叠；
- 绘图区严格裁剪，纵轴刻度宽度充足，适应不同 DPI 缩放与窗口尺寸。
"""
from __future__ import annotations

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QFontMetrics, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from ...config import FONT_MONO, IMU_TARGET_RATE_HZ, ThemeColors as TC
from ...protocol.bwt901cl import ImuSample


class DualRealtimeScope(QWidget):
    """工业双通道实时波形图组件（8 秒滑动窗口）。"""

    def __init__(self, window_seconds: float = 8.0, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(205)
        self.capacity = max(120, int(window_seconds * IMU_TARGET_RATE_HZ))
        self._data_top = np.zeros((4, self.capacity), dtype=float)  # roll, pitch, yaw, speed
        self._data_bot = np.zeros((6, self.capacity), dtype=float)  # ax, ay, az, gx/100, gy/100, gz/100
        self._write_idx = 0
        self._count = 0
        self._dirty = False

    def clear(self) -> None:
        self._write_idx = 0
        self._count = 0
        self._dirty = True
        self.update()

    def push_sample(self, sample: ImuSample, stage_speed_mm_s: float) -> None:
        i = self._write_idx % self.capacity
        self._data_top[0, i] = sample.roll
        self._data_top[1, i] = sample.pitch
        self._data_top[2, i] = sample.yaw * 0.5
        self._data_top[3, i] = stage_speed_mm_s

        self._data_bot[0, i] = sample.ax
        self._data_bot[1, i] = sample.ay
        self._data_bot[2, i] = sample.az
        self._data_bot[3, i] = sample.gx / 100.0
        self._data_bot[4, i] = sample.gy / 100.0
        self._data_bot[5, i] = sample.gz / 100.0

        self._write_idx += 1
        self._count = min(self.capacity, self._count + 1)
        self._dirty = True

    def refresh_view(self) -> None:
        if self._dirty:
            self._dirty = False
            self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        outer = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        p.fillRect(outer, QColor("#0d121a"))
        p.setPen(QPen(QColor(TC.BORDER), 1))
        p.drawRoundedRect(outer, 6, 6)

        gap = 8.0
        h_half = max(60.0, (outer.height() - gap - 12.0) * 0.5)
        r_top = QRectF(outer.left() + 6, outer.top() + 6, outer.width() - 12, h_half)
        r_bot = QRectF(outer.left() + 6, r_top.bottom() + gap, outer.width() - 12, h_half)

        top_series = [
            (0, TC.ROLL, "Roll°", 1.5),
            (1, TC.PITCH, "Pitch°", 1.5),
            (2, TC.YAW, "0.5×Yaw°", 1.2),
            (3, TC.WARNING, "速度mm/s", 1.7),
        ]
        bot_series = [
            (0, TC.ROLL, "Ax(g)", 1.3),
            (1, TC.PITCH, "Ay(g)", 1.3),
            (2, TC.WARNING, "Az(g)", 1.3),
            (3, TC.PURPLE, "Gx/100", 1.1),
            (4, TC.CYAN, "Gy/100", 1.1),
            (5, "#f783ac", "Gz/100", 1.1),
        ]

        self._draw_channel(p, r_top, self._data_top, top_series, min_span=40.0, unit_title="姿态/速度")
        self._draw_channel(p, r_bot, self._data_bot, bot_series, min_span=2.2, unit_title="加计/陀螺")
        p.end()

    def _draw_channel(
        self,
        p: QPainter,
        area: QRectF,
        buf: np.ndarray,
        series_cfg: list[tuple[int, str, str, float]],
        min_span: float,
        unit_title: str,
    ) -> None:
        # 独立顶部 18px 图例栏 + 左侧 48px 刻度栏，彻底分离图例与波形绘图区
        header_h = 18.0
        left_w = 50.0
        header_rect = QRectF(area.left() + left_w, area.top(), max(40.0, area.width() - left_w), header_h)
        box = QRectF(
            area.left() + left_w,
            area.top() + header_h,
            max(40.0, area.width() - left_w),
            max(28.0, area.height() - header_h),
        )

        # 图例栏背景与文字
        p.fillRect(header_rect, QColor("#111824"))
        p.setPen(QPen(QColor("#1e293b"), 1))
        p.drawRect(header_rect)
        leg_font = QFont(FONT_MONO, 8)
        p.setFont(leg_font)
        fm = QFontMetrics(leg_font)
        lx = header_rect.left() + 8.0
        ly = header_rect.center().y() + fm.ascent() * 0.35
        for _, col_hex, name, _ in series_cfg:
            item_w = 16.0 + fm.horizontalAdvance(name) + 12.0
            if lx + item_w > header_rect.right() - 4.0:
                break
            p.setPen(QPen(QColor(col_hex), 2.2))
            p.drawLine(QPointF(lx, header_rect.center().y()), QPointF(lx + 11.0, header_rect.center().y()))
            p.setPen(QColor("#cbd5e1"))
            p.drawText(QPointF(lx + 14.0, ly), name)
            lx += item_w

        # 绘图区背景与网格
        p.fillRect(box, QColor("#0a0f16"))
        p.setPen(QPen(QColor("#1e293b"), 1))
        p.drawRect(box)

        p.setPen(QPen(QColor("#192332"), 1, Qt.DotLine))
        for k in (0.25, 0.5, 0.75):
            y = box.top() + box.height() * k
            p.drawLine(QPointF(box.left(), y), QPointF(box.right(), y))
        for k in (0.2, 0.4, 0.6, 0.8):
            x = box.left() + box.width() * k
            p.drawLine(QPointF(x, box.top()), QPointF(x, box.bottom()))

        n = self._count
        if n >= 2:
            indices = (np.arange(self._write_idx - n, self._write_idx)) % self.capacity
            sub = buf[:, indices]
            peak = max(min_span * 0.5, float(np.max(np.abs(sub))) * 1.12)
        else:
            sub = None
            peak = min_span * 0.5

        mid_y = box.center().y()
        p.setPen(QPen(QColor("#2c3c52"), 1))
        p.drawLine(QPointF(box.left(), mid_y), QPointF(box.right(), mid_y))

        # 左侧纵轴刻度与名称
        p.setFont(QFont(FONT_MONO, 7))
        p.setPen(QColor(TC.TEXT_MUTED))
        p.drawText(QRectF(area.left(), box.top() - 1, left_w - 5, 13), Qt.AlignRight | Qt.AlignTop, f"+{peak:.1f}")
        p.drawText(QRectF(area.left(), mid_y - 7, left_w - 5, 14), Qt.AlignRight | Qt.AlignVCenter, unit_title)
        p.drawText(QRectF(area.left(), box.bottom() - 12, left_w - 5, 13), Qt.AlignRight | Qt.AlignBottom, f"-{peak:.1f}")

        # 裁剪绘图区后绘制曲线，确保绝不越出边界与图例区重叠
        if sub is not None and n >= 2:
            p.save()
            p.setClipRect(box.adjusted(1, 1, -1, -1))
            step = max(1, n // max(200, int(box.width())))
            xs_idx = np.arange(0, n, step)
            px = box.left() + (xs_idx / max(1, self.capacity - 1)) * box.width()
            half_h = box.height() * 0.44
            for row_i, col_hex, _, width in series_cfg:
                ys = mid_y - (sub[row_i, xs_idx] / peak) * half_h
                pts = [QPointF(float(x), float(y)) for x, y in zip(px, ys)]
                p.setPen(QPen(QColor(col_hex), width))
                p.drawPolyline(QPolygonF(pts))
            p.restore()
