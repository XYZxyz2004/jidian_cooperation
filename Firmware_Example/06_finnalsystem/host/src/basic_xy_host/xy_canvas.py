"""纯 PySide6 QPainter 实现的 XY 工作台实时坐标与轨迹画布（等比例 1:1，无 matplotlib 依赖）。"""
from __future__ import annotations

import math
from collections import deque
from itertools import pairwise

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QMouseEvent, QPainter, QPen
from PySide6.QtWidgets import QWidget

from .protocol import CommandType, MotionPath


class XYCanvasWidget(QWidget):
    """等比例 1:1 XY 实时位置、目标点、轨迹与插补预览画布。"""

    mouse_coord_moved = Signal(float, float)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(460, 380)
        self.setMouseTracking(True)
        self.compact = False

        # 显示视野与物理有效行程 (0~200 mm)
        self.view_min = -10.0
        self.view_max = 220.0
        self.stage_size = 200.0

        self.curr_x = 0.0
        self.curr_y = 0.0
        self.has_position = False
        self.snapshot = False
        self.target_pt: tuple[float, float] | None = None
        self.preview_pts: list[tuple[float, float]] = []
        self.has_approach = False
        self.trail: deque[tuple[float, float]] = deque(maxlen=1500)

        self._plot_rect = QRectF()

    def update_position(self, x: float, y: float) -> None:
        if not self.has_position or self.snapshot:
            # A break in telemetry is not measured travel between two coordinates.
            self.trail.clear()
        self.has_position = True
        self.snapshot = False
        self.curr_x = float(x)
        self.curr_y = float(y)
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= 0.15:
            self.trail.append((self.curr_x, self.curr_y))
        self.update()

    def set_target(self, x: float, y: float) -> None:
        self.preview_pts.clear()
        self.has_approach = False
        self.target_pt = (float(x), float(y))
        self.update()

    def invalidate_position(self) -> None:
        self.has_position = False
        self.snapshot = False
        self.update()

    def mark_snapshot(self) -> None:
        self.snapshot = self.has_position
        self.update()

    def set_path(self, path: MotionPath) -> None:
        """预览和下发共用记录。只有 02 定位段使用单独的引导线。"""
        first = path.segments[0]
        points = []
        self.has_approach = False
        if self.has_position and not self.snapshot:
            here = (self.curr_x, self.curr_y)
            if first[0] == CommandType.MOVE_ABS and here != first[1:]:
                points.append(here)
                self.has_approach = True
            elif first[0] == CommandType.LINE_INTERP:
                points.append(here)
        for kind, *params in path.segments:
            if kind in (CommandType.MOVE_ABS, CommandType.LINE_INTERP):
                points.append(tuple(params))
            elif kind == CommandType.ARC_INTERP:
                arc = self._arc_points(*params)
                points.extend(arc[1:] if points else arc)
        points[-1] = path.endpoint
        self.preview_pts = points
        self.target_pt = path.endpoint
        self.update()

    @staticmethod
    def _arc_points(xc, yc, radius, a0_deg, a1_deg, clockwise):
        # Match XYplatform.cpp, including a complete revolution in either direction.
        step_sign = -1.0 if clockwise else 1.0
        span = ((a1_deg - a0_deg) * step_sign) % 360.0
        if span == 0:
            span = 360.0

        n = max(24, int(span / 3.0))
        pts: list[tuple[float, float]] = []
        for i in range(n + 1):
            ang = math.radians(a0_deg + step_sign * span * (i / n))
            pts.append((xc + radius * math.cos(ang), yc + radius * math.sin(ang)))
        return pts

    def clear_trajectory(self) -> None:
        self.trail.clear()
        self.clear_plan()

    def clear_plan(self) -> None:
        self.preview_pts.clear()
        self.has_approach = False
        self.target_pt = None
        self.update()

    def _world_to_screen(self, wx: float, wy: float) -> QPointF:
        r = self._plot_rect
        span = self.view_max - self.view_min
        sx = r.left() + (wx - self.view_min) / span * r.width()
        sy = r.bottom() - (wy - self.view_min) / span * r.height()
        return QPointF(sx, sy)

    def _screen_to_world(self, pos: QPointF) -> tuple[float, float] | None:
        r = self._plot_rect
        if r.width() <= 1.0 or not r.contains(pos):
            return None
        span = self.view_max - self.view_min
        wx = self.view_min + (pos.x() - r.left()) / r.width() * span
        wy = self.view_min + (r.bottom() - pos.y()) / r.height() * span
        return wx, wy

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        w = self._screen_to_world(event.position())
        if w is not None:
            self.mouse_coord_moved.emit(w[0], w[1])
        super().mouseMoveEvent(event)

    def paintEvent(self, event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)

        rect = self.rect()
        p.fillRect(rect, QColor("#0d131d"))

        # 计算严格 1:1 正方形绘图区（预留上下标题/图例安全条，彻底杜绝遮挡）
        pad_l, pad_r, pad_t, pad_b = (46, 42, 23, 23) if self.compact else (52, 54, 34, 48)
        avail_w = max(120, rect.width() - pad_l - pad_r)
        avail_h = max(60, rect.height() - pad_t - pad_b)
        side = float(min(avail_w, avail_h))
        left = pad_l + (avail_w - side) * 0.5
        top = pad_t + (avail_h - side) * 0.5
        self._plot_rect = QRectF(left, top, side, side)

        # 顶部 HUD 信息条
        p.setFont(QFont("Microsoft YaHei UI", 9, QFont.Bold))
        p.setPen(QColor("#94a3b8"))
        p.drawText(12, 17 if self.compact else 21, "平台 XY" if self.compact else "XY 实时坐标监控 (1:1 等比例)")
        p.setPen(QColor("#f59e0b"))
        position = "上次位置" if self.snapshot else "当前位置"
        p.drawText(
            rect.adjusted(0, 5, -14, 0),
            Qt.AlignTop | Qt.AlignRight,
            f"{position}: ({self.curr_x:.2f}, {self.curr_y:.2f}) mm"
            if self.has_position else "当前位置: —",
        )

        # 绘图区底色与外框
        p.fillRect(self._plot_rect, QColor("#111a28"))
        p.setPen(QPen(QColor("#2c3e55"), 1.2))
        p.drawRect(self._plot_rect)

        # 网格线与刻度 (0, 50, 100, 150, 200)
        p.setFont(QFont("Consolas", 8))
        for val in range(0, 221, 10):
            major = (val % 50 == 0) or val == 0 or val == 200
            grid_pen = QPen(QColor("#24354c" if major else "#182436"), 1.0 if major else 0.7)
            p.setPen(grid_pen)
            pt_v0 = self._world_to_screen(val, self.view_min)
            pt_v1 = self._world_to_screen(val, self.view_max)
            p.drawLine(pt_v0, pt_v1)

            pt_h0 = self._world_to_screen(self.view_min, val)
            pt_h1 = self._world_to_screen(self.view_max, val)
            p.drawLine(pt_h0, pt_h1)

        # 坐标轴数字刻度
        p.setPen(QColor("#94a3b8"))
        for tick in (0, 50, 100, 150, 200):
            px = self._world_to_screen(tick, self.view_min)
            p.drawText(QRectF(px.x() - 18, self._plot_rect.bottom() + 4, 36, 14), Qt.AlignCenter, str(tick))
            py = self._world_to_screen(self.view_min, tick)
            p.drawText(
                QRectF(self._plot_rect.left() - 38, py.y() - 7, 32, 14),
                Qt.AlignRight | Qt.AlignVCenter,
                str(tick),
            )
        p.drawText(QRectF(self._plot_rect.right() + 6, self._plot_rect.bottom() - 8, 46, 16), Qt.AlignLeft | Qt.AlignVCenter, "X(mm)")
        p.drawText(
            QRectF(self._plot_rect.left() - 48, self._plot_rect.top() - 14, 42, 14),
            Qt.AlignRight | Qt.AlignVCenter,
            "Y(mm)",
        )

        # 裁剪内部轨迹绘制区域
        p.save()
        p.setClipRect(self._plot_rect.adjusted(1, 1, -1, -1))

        # 有效工作区边界 [0, 200] x [0, 200]
        p00 = self._world_to_screen(0.0, 0.0)
        p200 = self._world_to_screen(self.stage_size, self.stage_size)
        ws_rect = QRectF(p00.x(), p200.y(), p200.x() - p00.x(), p00.y() - p200.y())
        p.setPen(QPen(QColor("#3b82f6"), 1.4, Qt.DashLine))
        p.drawRect(ws_rect)

        # 点位只标示定位方向，与真正的直线/圆弧插补轮廓分开显示。
        if len(self.preview_pts) >= 2:
            if self.has_approach:
                p.setPen(QPen(QColor("#fb923c"), 1.6, Qt.DashLine))
                p.drawLine(self._world_to_screen(*self.preview_pts[0]), self._world_to_screen(*self.preview_pts[1]))
            p.setPen(QPen(QColor("#22c55e"), 1.6, Qt.DashDotLine))
            outline = self.preview_pts[1:] if self.has_approach else self.preview_pts
            for a, b in pairwise(outline):
                p.drawLine(self._world_to_screen(a[0], a[1]), self._world_to_screen(b[0], b[1]))

        # 实时运动轨迹
        if len(self.trail) >= 2:
            p.setPen(QPen(QColor("#38bdf8"), 2.0))
            for a, b in pairwise(self.trail):
                p.drawLine(self._world_to_screen(a[0], a[1]), self._world_to_screen(b[0], b[1]))

        # 目标位置绿方框
        if self.target_pt is not None:
            tp = self._world_to_screen(self.target_pt[0], self.target_pt[1])
            p.setPen(QPen(QColor("#22c55e"), 2.0))
            p.setBrush(QColor(34, 197, 94, 70))
            p.drawRect(QRectF(tp.x() - 5, tp.y() - 5, 10, 10))

        # 当前滑台十字准星与琥珀圆点
        if self.has_position and not self.snapshot:
            cp = self._world_to_screen(self.curr_x, self.curr_y)
            p.setPen(QPen(QColor(245, 158, 11, 110), 1.0, Qt.DotLine))
            p.drawLine(QPointF(self._plot_rect.left(), cp.y()), QPointF(self._plot_rect.right(), cp.y()))
            p.drawLine(QPointF(cp.x(), self._plot_rect.top()), QPointF(cp.x(), self._plot_rect.bottom()))
            p.setPen(QPen(QColor("#fbbf24"), 2.0))
            p.setBrush(QColor("#f59e0b"))
            p.drawEllipse(cp, 5.5, 5.5)
        p.restore()

        if self.compact:
            p.end()
            return
        # 底部图例条
        p.setFont(QFont("Microsoft YaHei UI", 8))
        p.setPen(QColor("#94a3b8"))
        p.drawText(
            QRectF(12, rect.height() - 20, rect.width() - 24, 16),
            Qt.AlignCenter,
            "200 × 200 mm    青线 · 脉冲轨迹    橙虚线 · 定位    绿线 · 插补    黄点 · 当前位置",
        )
