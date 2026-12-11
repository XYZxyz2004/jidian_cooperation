"""双滚珠丝杠 XY 工作台数字孪生画布组件。

集成了：
1. 物理工作台 200×200 mm 坐标栅格与双滚珠丝杠十字滑台导轨动态可视化；
2. 虚拟电子围栏（安全外边界框 + 红色斜线阴影内部禁区 Keep-out Zone）；
3. 多图层轨迹渲染：原始/示教轨迹、几何规整理想轨迹、插补规划路径、工作台实际执行轨迹；
4. 双光标对比：工作台滑块十字准星 vs 模式四空中笔尖光标 + 模式二局部工件零点标记；
5. 明确标注【位置源：开环脉冲推算 / 数字孪生指令位置】（严谨对齐无编码器硬件事实）。
"""
from __future__ import annotations

import math
from typing import Optional, Sequence

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QFontMetrics,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
)
from PySide6.QtWidgets import QWidget

from ...config import ElectronicFenceConfig, FONT_MONO, ThemeColors as TC
from ...core.geometry import Point2D, sample_arc


class XYDigitalTwinCanvas(QWidget):
    """双滚珠丝杠 XY 平台俯视数字孪生画布（左下角为机械零点 (0,0)，X 向右，Y 向上）。"""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumSize(420, 340)
        self.travel_x = 200.0
        self.travel_y = 200.0
        self.fence = ElectronicFenceConfig()
        self.mode_banner = "模式一：体感控制"
        self.position_source_tag = "开环脉冲推算 / 孪生位置"

        # 轨迹图层
        self.raw_strokes: list[list[Point2D]] = []
        self.ideal_path: list[Point2D] = []
        self.plan_segments: list[dict] = []
        self.stage_trail: list[Point2D] = []

        # 光标与状态
        self.stage_pos: Point2D = (100.0, 100.0)
        self.pen_pos: Optional[Point2D] = None
        self.pen_down: bool = False
        self.local_zero: Optional[Point2D] = None
        self.fence_alert: str = ""

        # 视图交互（滚轮缩放 + 左键拖拽平移 + 双击复位）
        self.zoom = 1.0
        self.pan = QPointF(0.0, 0.0)
        self._drag_last: Optional[QPointF] = None

    def reset_view(self) -> None:
        self.zoom = 1.0
        self.pan = QPointF(0.0, 0.0)
        self.update()

    def set_scene_data(
        self,
        mode_banner: str,
        stage_pos: Point2D,
        fence: ElectronicFenceConfig,
        raw_strokes: Sequence[Sequence[Point2D]] = (),
        ideal_path: Sequence[Point2D] = (),
        plan_segments: Sequence[dict] = (),
        stage_trail: Sequence[Point2D] = (),
        pen_pos: Optional[Point2D] = None,
        pen_down: bool = False,
        local_zero: Optional[Point2D] = None,
        fence_alert: str = "",
    ) -> None:
        self.mode_banner = mode_banner
        self.stage_pos = stage_pos
        self.fence = fence
        self.raw_strokes = [list(s) for s in raw_strokes]
        self.ideal_path = list(ideal_path)
        self.plan_segments = list(plan_segments)
        self.stage_trail = list(stage_trail)
        self.pen_pos = pen_pos
        self.pen_down = pen_down
        self.local_zero = local_zero
        self.fence_alert = fence_alert
        self.update()

    def _stage_box(self, rect: QRectF) -> QRectF:
        pad_l, pad_r, pad_t, pad_b = 52.0, 26.0, 48.0, 52.0
        avail_w = max(40.0, rect.width() - pad_l - pad_r)
        avail_h = max(40.0, rect.height() - pad_t - pad_b)
        scale = min(avail_w / self.travel_x, avail_h / self.travel_y) * self.zoom
        w = self.travel_x * scale
        h = self.travel_y * scale
        x0 = rect.left() + pad_l + (avail_w - w) * 0.5 + self.pan.x()
        y0 = rect.bottom() - pad_b - (avail_h - h) * 0.5 + self.pan.y()
        return QRectF(x0, y0 - h, w, h)

    def _to_px(self, x_mm: float, y_mm: float, box: QRectF) -> QPointF:
        return QPointF(
            box.left() + (x_mm / self.travel_x) * box.width(),
            box.bottom() - (y_mm / self.travel_y) * box.height(),
        )

    def wheelEvent(self, event) -> None:  # noqa: N802
        factor = 1.0014 ** event.angleDelta().y()
        self.zoom = max(0.45, min(5.0, self.zoom * factor))
        self.update()

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton:
            self._drag_last = event.position()

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._drag_last is not None:
            self.pan += event.position() - self._drag_last
            self._drag_last = event.position()
            self.update()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        self._drag_last = None

    def mouseDoubleClickEvent(self, event) -> None:  # noqa: N802
        self.reset_view()

    def export_png(self, file_path: str, scale: int = 2) -> bool:
        img = self.grab().toImage()
        if scale > 1:
            img = img.scaled(img.size() * scale, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        return img.save(file_path)

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        rect = QRectF(self.rect()).adjusted(1, 1, -1, -1)

        grad = QLinearGradient(rect.topLeft(), rect.bottomRight())
        grad.setColorAt(0.0, QColor("#121924"))
        grad.setColorAt(1.0, QColor("#0a0e14"))
        p.fillRect(rect, grad)
        p.setPen(QPen(QColor(TC.BORDER), 1))
        p.drawRoundedRect(rect, 7, 7)

        box = self._stage_box(rect)
        # 严格限制画布绘制区域在上下 HUD 条之间，避免缩放/平移后与 HUD 文字重叠
        p.save()
        p.setClipRect(rect.adjusted(2, 24, -2, -22))
        self._draw_grid_and_screws(p, box)
        self._draw_electronic_fence(p, box)
        self._draw_plan_segments(p, box)
        self._draw_raw_strokes(p, box)
        self._draw_ideal_path(p, box)
        self._draw_stage_trail(p, box)
        self._draw_gantry_and_cursors(p, box)
        p.restore()
        self._draw_hud(p, rect)
        p.end()

    def _draw_grid_and_screws(self, p: QPainter, box: QRectF) -> None:
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#0d131c"))
        p.drawRect(box)

        font = QFont(FONT_MONO, 7)
        p.setFont(font)
        fm = QFontMetrics(font)

        step = 10.0
        x = 0.0
        while x <= self.travel_x + 1e-5:
            major = abs((x / 50.0) - round(x / 50.0)) < 1e-5
            p.setPen(QPen(QColor(TC.GRID_MAJOR if major else TC.GRID_MINOR), 1.0))
            p0 = self._to_px(x, 0.0, box)
            p1 = self._to_px(x, self.travel_y, box)
            p.drawLine(p0, p1)
            if major:
                lbl = f"{x:.0f}"
                p.setPen(QColor(TC.TEXT_MUTED))
                p.drawText(QPointF(p0.x() - fm.horizontalAdvance(lbl) * 0.5, box.bottom() + 14), lbl)
            x += step

        y = 0.0
        while y <= self.travel_y + 1e-5:
            major = abs((y / 50.0) - round(y / 50.0)) < 1e-5
            p.setPen(QPen(QColor(TC.GRID_MAJOR if major else TC.GRID_MINOR), 1.0))
            p0 = self._to_px(0.0, y, box)
            p1 = self._to_px(self.travel_x, y, box)
            p.drawLine(p0, p1)
            if major:
                lbl = f"{y:.0f}"
                p.setPen(QColor(TC.TEXT_MUTED))
                p.drawText(QPointF(box.left() - 6 - fm.horizontalAdvance(lbl), p0.y() + 3), lbl)
            y += step

        # 双滚珠丝杠外框与基准轴
        p.setPen(QPen(QColor("#445873"), 1.6))
        p.setBrush(Qt.NoBrush)
        p.drawRect(box)
        p.setPen(QPen(QColor(TC.TEXT_MUTED), 1))
        p.drawText(QPointF(box.right() - 42, box.bottom() + 24), "X (mm)")
        p.drawText(QPointF(box.left() - 40, box.top() - 7), "Y (mm)")

    def _draw_electronic_fence(self, p: QPainter, box: QRectF) -> None:
        if not self.fence.enabled:
            return
        tl = self._to_px(self.fence.min_x, self.fence.max_y, box)
        br = self._to_px(self.fence.max_x, self.fence.min_y, box)
        fence_rect = QRectF(tl, br)
        pen = QPen(QColor(TC.FENCE_SAFE), 1.2, Qt.DashLine)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        p.drawRect(fence_rect)

        if self.fence.keepout_enabled:
            kx0 = min(self.fence.keepout_x0, self.fence.keepout_x1)
            kx1 = max(self.fence.keepout_x0, self.fence.keepout_x1)
            ky0 = min(self.fence.keepout_y0, self.fence.keepout_y1)
            ky1 = max(self.fence.keepout_y0, self.fence.keepout_y1)
            ktl = self._to_px(kx0, ky1, box)
            kbr = self._to_px(kx1, ky0, box)
            krect = QRectF(ktl, kbr)
            fill = QColor(TC.FENCE_KEEPOUT)
            fill.setAlpha(45)
            p.setBrush(QBrush(fill, Qt.BDiagPattern))
            p.setPen(QPen(QColor(TC.FENCE_KEEPOUT), 1.4, Qt.SolidLine))
            p.drawRect(krect)
            # 禁区标签置顶靠左绘制在半透明底条上，避免与滑台中心十字光标重叠
            lbl_font = QFont(FONT_MONO, 7)
            p.setFont(lbl_font)
            tag_rect = QRectF(krect.left() + 2, krect.top() - 15, max(76.0, krect.width()), 14)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(224, 49, 49, 175))
            p.drawRoundedRect(tag_rect, 3, 3)
            p.setPen(QColor("#ffffff"))
            p.drawText(tag_rect, Qt.AlignCenter, "电子禁区 KEEP-OUT")

    def _draw_polyline(self, p: QPainter, pts: Sequence[Point2D], box: QRectF) -> None:
        if len(pts) < 2:
            return
        path = QPainterPath(self._to_px(pts[0][0], pts[0][1], box))
        for x, y in pts[1:]:
            path.lineTo(self._to_px(x, y, box))
        p.drawPath(path)

    def _draw_plan_segments(self, p: QPainter, box: QRectF) -> None:
        if not self.plan_segments:
            return
        cur = self.stage_pos
        for seg in self.plan_segments:
            kind = seg.get("type")
            if kind == "move":
                p.setPen(QPen(QColor("#6c7a8e"), 1.1, Qt.DotLine))
                nxt = (seg["x"], seg["y"])
                p.drawLine(self._to_px(*cur, box), self._to_px(*nxt, box))
                cur = nxt
            elif kind == "line":
                p.setPen(QPen(QColor(TC.CYAN), 1.3, Qt.DashLine))
                p0, p1 = (seg["x0"], seg["y0"]), (seg["x1"], seg["y1"])
                p.drawLine(self._to_px(*p0, box), self._to_px(*p1, box))
                cur = p1
            elif kind == "arc":
                p.setPen(QPen(QColor(TC.CYAN), 1.3, Qt.DashLine))
                arc_pts = sample_arc((seg["cx"], seg["cy"]), seg["r"], seg["a0"], seg["a1"], bool(seg.get("cw")), n=48)
                self._draw_polyline(p, arc_pts, box)
                if arc_pts:
                    cur = arc_pts[-1]

    def _draw_raw_strokes(self, p: QPainter, box: QRectF) -> None:
        if not self.raw_strokes:
            return
        p.setPen(QPen(QColor(TC.TRAJ_CMD), 2.0, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.setBrush(Qt.NoBrush)
        for s in self.raw_strokes:
            self._draw_polyline(p, s, box)

    def _draw_ideal_path(self, p: QPainter, box: QRectF) -> None:
        if len(self.ideal_path) < 2:
            return
        p.setPen(QPen(QColor(TC.TRAJ_IDEAL), 2.3, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.setBrush(Qt.NoBrush)
        self._draw_polyline(p, self.ideal_path, box)

    def _draw_stage_trail(self, p: QPainter, box: QRectF) -> None:
        if len(self.stage_trail) < 2:
            return
        col = QColor(TC.TRAJ_STAGE)
        col.setAlpha(210)
        p.setPen(QPen(col, 1.8, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.setBrush(Qt.NoBrush)
        self._draw_polyline(p, self.stage_trail, box)

    def _draw_gantry_and_cursors(self, p: QPainter, box: QRectF) -> None:
        sx, sy = self.stage_pos
        sp = self._to_px(sx, sy, box)

        # 双滚珠丝杠导轨横梁与纵梁（数字孪生机械结构投影）
        rail_pen = QPen(QColor(255, 212, 59, 55), 1.2, Qt.DashDotLine)
        p.setPen(rail_pen)
        p.drawLine(QPointF(sp.x(), box.top()), QPointF(sp.x(), box.bottom()))
        p.drawLine(QPointF(box.left(), sp.y()), QPointF(box.right(), sp.y()))

        # 模式二局部零点标记 (G54)
        if self.local_zero is not None:
            zp = self._to_px(self.local_zero[0], self.local_zero[1], box)
            p.setPen(QPen(QColor(TC.PURPLE), 1.4))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(zp, 6, 6)
            p.drawLine(zp + QPointF(-8, 0), zp + QPointF(8, 0))
            p.drawLine(zp + QPointF(0, -8), zp + QPointF(0, 8))

        # 工作台十字滑块实体光标
        p.setBrush(QColor(252, 196, 25, 45))
        p.setPen(QPen(QColor(TC.TRAJ_STAGE), 1.8))
        p.drawRect(QRectF(sp.x() - 7, sp.y() - 7, 14, 14))
        p.drawLine(sp + QPointF(-11, 0), sp + QPointF(11, 0))
        p.drawLine(sp + QPointF(0, -11), sp + QPointF(0, 11))

        # 模式四虚拟空中笔尖光标
        if self.pen_pos is not None:
            pp = self._to_px(self.pen_pos[0], self.pen_pos[1], box)
            if self.pen_down:
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(51, 154, 240, 75))
                p.drawEllipse(pp, 9.0, 9.0)
                p.setBrush(QColor(TC.PRIMARY))
                p.setPen(QPen(QColor("#ffffff"), 1.1))
                p.drawEllipse(pp, 4.2, 4.2)
            else:
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor("#74c0fc"), 1.4, Qt.DashLine))
                p.drawEllipse(pp, 5.0, 5.0)

    def _draw_hud(self, p: QPainter, rect: QRectF) -> None:
        p.setFont(QFont(FONT_MONO, 8))
        p.setPen(QColor(TC.TEXT))
        p.drawText(
            rect.adjusted(10, 7, -10, 0),
            Qt.AlignLeft | Qt.AlignTop,
            f"[{self.mode_banner}] 缩放 {self.zoom:.2f}×",
        )
        p.setPen(QColor(TC.WARNING))
        p.drawText(
            rect.adjusted(10, 7, -10, 0),
            Qt.AlignRight | Qt.AlignTop,
            f"滑台({self.stage_pos[0]:.2f}, {self.stage_pos[1]:.2f}) mm [{self.position_source_tag}]",
        )

        # 图例与电子围栏告警
        legend = "图例: ■琥珀=滑台轨迹  ■蓝=手绘/示教参考  ■绿=规整理想图形  ┄青=插补规划"
        p.setPen(QColor(TC.DANGER if self.fence_alert else TC.TEXT_MUTED))
        bottom_txt = f"⚠ {self.fence_alert}" if self.fence_alert else legend
        p.drawText(rect.adjusted(10, 0, -10, -6), Qt.AlignLeft | Qt.AlignBottom, bottom_txt)
