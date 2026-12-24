"""Metric XY plot and time traces for the IMU bench."""

from math import ceil, cos, floor, hypot, log10, pi, radians, sin

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QWidget

from .ui import BLUE

GREEN = "#008879"
AMBER = "#be641a"
VIOLET = "#8250cf"
CONTOUR = "#cf245e"
GREY = "#66758a"


def tick_step(size):
    mag = 10 ** floor(log10(max(size, 0.000001)))
    return next(f * mag for f in (1, 2, 5, 10) if f * mag >= size)


def fit_xy(path, width, height):
    """Fit the entire measured path at a uniform XY scale, even for a selection."""
    low, high = path.min(axis=0), path.max(axis=0)
    size = np.maximum([width, height], 1)
    span = np.max((high - low) / size)
    return (high + low) / 2, 1 / span if span > 1e-9 else 1.0


def setup(widget):
    p = QPainter(widget)
    p.setRenderHint(QPainter.Antialiasing)
    p.fillRect(widget.rect(), QColor("white"))
    font = QFont("Consolas")
    font.setPixelSize(12)
    p.setFont(font)
    return p


def stroke(p, x, y, color, width=1.8, style=Qt.SolidLine):
    if len(x) < 2:
        return
    path = QPainterPath(QPointF(x[0], y[0]))
    for xx, yy in zip(x[1:], y[1:]):
        path.lineTo(xx, yy)
    p.setPen(QPen(QColor(color), width, style, Qt.RoundCap, Qt.RoundJoin))
    p.drawPath(path)


def draw_predictions(p, xy, before, after, px, py, width=2.1):
    """Keep each dashed forecast attached to its own measured anchor."""
    for anchor, points, color in ((xy[0], before, VIOLET), (xy[-1], after, AMBER)):
        if points is not None and len(points):
            x, y = np.vstack((anchor, points)).T
            stroke(p, px(x), py(y), color, width, Qt.DashLine)


def draw_outline(p, outline, px, py, *, compact=False):
    """Paint the same centered geometry that is used to calculate path records."""
    if outline is None:
        return
    p.save()
    cx, cy = outline.centroid_mm
    marker = QPointF(px(cx), py(cy))
    pen = QPen(QColor(CONTOUR), 1.4 if compact else 2.0, Qt.DashLine, Qt.FlatCap, Qt.RoundJoin)
    pen.setDashPattern([3, 2] if compact else [5, 3])
    p.setPen(pen)
    p.setBrush(Qt.NoBrush)
    if outline.radius_mm:
        radius = abs(px(cx + outline.radius_mm) - px(cx))
        p.drawEllipse(marker, radius, radius)
    else:
        path = QPainterPath()
        for i, (x, y) in enumerate(outline.vertices_mm):
            point = QPointF(px(x), py(y))
            if i == 0:
                path.moveTo(point)
            else:
                path.lineTo(point)
        path.closeSubpath()
        p.drawPath(path)
    # A ring plus cross is visible on both a blank interior and a noisy pen trace.
    p.translate(marker)
    r = 3 if compact else 5
    p.setBrush(Qt.white)
    p.setPen(QPen(QColor(CONTOUR), 1.5))
    p.drawEllipse(QPointF(0, 0), r, r)
    p.drawLine(-r - 3, 0, r + 3, 0)
    p.drawLine(0, -r - 3, 0, r + 3)
    p.restore()


def interpolation_marks(outline, px, py):
    """Screen anchors in execution order, then arrow centers and unit tangents."""
    if outline.radius_mm:
        cx, cy = outline.centroid_mm
        radius = outline.radius_mm
        angle = radians(outline.start_angle_deg)
        start = QPointF(px(cx + radius * cos(angle)), py(cy + radius * sin(angle)))
        # The physical Y axis points up. Qt screen Y increases downwards.
        sign = -1 if outline.clockwise else 1
        arrows = []
        for delta in (pi / 3, pi, 5 * pi / 3):
            a = angle + sign * delta
            x, y = cos(a), sin(a)
            at = QPointF(px(cx + radius * x), py(cy + radius * y))
            arrows.append((at, QPointF(-sign * y, -sign * x)))
        return [start], arrows

    points = [QPointF(px(x), py(y)) for x, y in outline.vertices_mm]
    arrows = []
    for a, b in zip(points, points[1:] + points[:1]):
        v = b - a
        length = hypot(v.x(), v.y())
        if length:
            arrows.append(((a + b) / 2, v / length))
    return points, arrows


def _coordinate_boxes(points, arrows, center, sizes, bounds, ticks=()):
    """Place labels around a frozen plot, favouring short leaders outside the contour."""
    avoid = [center, *points, *(at for at, _ in arrows)]
    contour = QPainterPath()
    if len(points) == 1:
        delta = points[0] - center
        r = hypot(delta.x(), delta.y())
        contour.addEllipse(center, r, r)
    else:
        contour.moveTo(points[0])
        for point in points[1:]:
            contour.lineTo(point)
        contour.closeSubpath()

    placed = []
    for anchor, (width, height) in zip(points, sizes):
        width = min(width, bounds.width())
        best = None
        # Close to an edge, shift sideways or stack another row. Never
        # re-fit the underlying data just to make space for a label.
        offsets = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1),
                   (1, -1), (-1, -1), (0, 2), (0, -2))
        positions = [
            (anchor.x() - width / 2 + dx * (width / 2 + 12),
             anchor.y() - height / 2 + dy * (height + 2))
            for dx, dy in offsets
        ]
        for edge in (bounds.left(), bounds.right() - width):
            positions.append((edge, anchor.y() - height / 2))
            for row in range(len(points)):
                y = bounds.top() + row * (bounds.height() - height) / max(1, len(points) - 1)
                positions.append((edge, y))
        for x, y in positions:
            x = min(max(x, bounds.left()), bounds.right() - width)
            y = min(max(y, bounds.top()), bounds.bottom() - height)
            box = QRectF(x, y, width, height)
            margin = box.adjusted(-3, -3, 3, 3)
            clear = box.adjusted(-7, -7, 7, 7)
            score = (sum(margin.intersects(other) for other in placed),
                     sum(margin.contains(p) for p in avoid),
                     sum(clear.contains(p) for p in avoid),
                     contour.intersects(margin),
                     sum(margin.intersects(tick) for tick in ticks),
                     (box.center() - anchor).manhattanLength())
            if best is None or score < best[0]:
                best = (score, box)
        placed.append(best[1])
    return placed


def draw_interpolation(p, outline, px, py, bounds, ticks=()):
    if outline is None or not outline.platform_points_mm:
        return
    p.save()
    points, arrows = interpolation_marks(outline, px, py)
    cx, cy = outline.centroid_mm
    center = QPointF(px(cx), py(cy))
    font = QFont("Microsoft YaHei UI")
    small = bounds.width() < 330 or bounds.height() < 165
    font.setPixelSize(11 if small else 12)
    if bounds.width() < 290:
        font.setStretch(84)
    p.setFont(font)
    fm = p.fontMetrics()
    labels = outline.coordinate_labels(compact=small)
    sizes = [(fm.horizontalAdvance(text) + 10, fm.height() + 4) for text in labels]
    boxes = _coordinate_boxes(points, arrows, center, sizes, bounds, ticks)
    color = QColor(CONTOUR)
    p.setPen(QPen(QColor("#d6698d"), 1))
    for anchor, box in zip(points, boxes):
        tip = QPointF(min(max(anchor.x(), box.left()), box.right()),
                      min(max(anchor.y(), box.top()), box.bottom()))
        p.drawLine(anchor, tip)

    # Keep the measured start/end dots visible inside the interpolation start ring.
    p.setPen(QPen(color, 1.8))
    p.setBrush(Qt.NoBrush)
    p.drawEllipse(points[0], 7.0, 7.0)
    p.setPen(QPen(Qt.white, 1.2))
    p.setBrush(color)
    for point in points[1:]:
        p.drawEllipse(point, 3.7, 3.7)
    for at, direction in arrows:
        normal = QPointF(-direction.y(), direction.x())
        size = min(6.5, max(2.0, min((at - pt).manhattanLength() for pt in points) * 0.42))
        arrow = QPainterPath(at + size * direction)
        arrow.lineTo(at - size * direction + 0.78 * size * normal)
        arrow.lineTo(at - 0.54 * size * direction)
        arrow.lineTo(at - size * direction - 0.78 * size * normal)
        arrow.closeSubpath()
        p.drawPath(arrow)

    for i, (box, text) in enumerate(zip(boxes, labels)):
        p.setPen(QPen(color if i == 0 else QColor("#e6a9be"), 1))
        p.setBrush(QColor("#fff1f6" if i == 0 else "#ffffff"))
        p.drawRoundedRect(box, 4, 4)
        p.setPen(QColor("#971542"))
        p.drawText(box, Qt.AlignCenter, text)
    p.restore()


def draw_outline_key(p, width):
    p.save()
    font = QFont("Microsoft YaHei UI")
    font.setPixelSize(12)
    p.setFont(font)
    p.setPen(QColor(CONTOUR))
    text = "┄ 标准轮廓   ⊕ 重心 (100, 100)   平台坐标 / mm"
    if p.fontMetrics().horizontalAdvance(text) > width - 6:
        text = "⊕ 重心 (100, 100)   平台坐标 / mm"
    p.drawText(QRectF(0, 0, width, 17), Qt.AlignCenter, text)
    p.restore()


def draw_endpoints(p, x, y, radius=4):
    # Leave a green rim visible even when the last sample lands on the first.
    p.setPen(QPen(QColor(GREEN), 1.5))
    p.setBrush(Qt.white)
    p.drawEllipse(QPointF(x[0], y[0]), radius + 1.5, radius + 1.5)
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(BLUE))
    p.drawEllipse(QPointF(x[-1], y[-1]), radius, radius)


class Plot(QWidget):
    def __init__(self, plane=False):
        super().__init__()
        self.plane = plane
        self.context = None
        self.outline = None
        self.start_prediction = None
        self.prediction = None
        self.data = np.empty((0, 3))
        self.colors = (BLUE, GREEN)
        self.range_mm = 0
        self.show_original = False
        self.limit = 0
        self.hover = None
        self.setMouseTracking(True)
        self.setMinimumSize(260, 140 if plane else 96)

    def set_data(self, rows, limit=0, *, context=None, start_prediction=None, prediction=None,
                 outline=None):
        self.outline = outline
        self.data = np.asarray(rows)
        self.context = context
        self.start_prediction = start_prediction
        self.prediction = prediction
        self.limit = limit
        self.update()

    def mouseMoveEvent(self, event):
        self.hover = event.position()
        self.update()

    def leaveEvent(self, event):
        self.hover = None
        self.update()

    def paintEvent(self, event):
        p = setup(self)
        r = QRectF(64, 19, self.width() - 95, self.height() - 48)
        data = self.data if len(self.data) else np.array([[0.0, 0.0, 0.0]])
        context = self.context
        if self.plane:
            # Maintain equal mm per pixel, including on a wide desktop.
            # Quantize the grid spacing, never the zoom. Snapping the plot
            # limits to the next grid step can shrink the whole track by 60%.
            # The origin and zoom rules are identical before and after pen-up.
            # Highlighting a selection still uses the full stroke for bounds.
            bounds = context if context is not None else data[:, 1 : 5 if self.show_original else 3]
            if not np.isfinite(bounds).all():
                p.end()
                return
            half = self.range_mm or max(25, np.abs(bounds).max() * 1.12)
            scale = min(r.width(), r.height()) / (2 * half)
            xspan, yspan = r.width() / (2 * scale), r.height() / (2 * scale)
            left, right = -xspan, xspan
            step = tick_step(54 / scale)
            xticks = np.arange(ceil(left / step), floor(right / step) + 1) * step
            yticks = np.arange(ceil(-yspan / step), floor(yspan / step) + 1) * step
        else:
            left, right = data[0, 0], max(data[0, 0] + 0.1, data[-1, 0])
            yspan = (
                tick_step(max(0.01, np.abs(data[:, 1:]).max(), self.limit) * 1.06 / 2)
                * 2
            )
            xticks = np.linspace(left, right, 6)
            yticks = np.linspace(-yspan, yspan, 5 if r.height() > 95 else 3)

        def px(x):
            return r.left() + (x - left) * r.width() / (right - left)

        def py(y):
            return r.center().y() - y * r.height() / (2 * yspan)

        for v in xticks:
            x = px(v)
            p.setPen(QColor("#b4c2d4" if v == 0 else "#e9eef4"))
            p.drawLine(QPointF(x, r.top()), QPointF(x, r.bottom()))
            p.setPen(QColor(GREY))
            caption = (
                f"{v:g}" if self.plane else f"{v:.{2 if right - left < 0.5 else 1}f}s"
            )
            p.drawText(QRectF(x - 30, r.bottom() + 4, 60, 19), Qt.AlignCenter, caption)
        for v in yticks:
            y = py(v)
            p.setPen(QColor("#b4c2d4" if v == 0 else "#e9eef4"))
            p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y))
            p.setPen(QColor(GREY))
            p.drawText(
                QRectF(1, y - 10, 55, 20), Qt.AlignRight | Qt.AlignVCenter, f"{v:.4g}"
            )
        p.setClipRect(r.adjusted(-3, -3, 3, 3))
        if self.plane:
            if len(self.data):
                x, y = px(data[:, 1]), py(data[:, 2])
                if context is not None and len(context) > len(data):
                    stroke(p, px(context[:, 0]), py(context[:, 1]), "#c3cede", 1.5)
                split = len(x)
                if data.shape[1] >= 6:
                    if self.show_original:
                        stroke(p, px(data[:, 3]), py(data[:, 4]), AMBER, 1.4)
                    active = np.flatnonzero(data[:, 5])
                    if len(active):
                        split = active[0]
                        stroke(
                            p,
                            x[max(0, split - 1) :],
                            y[max(0, split - 1) :],
                            AMBER,
                            2.1,
                        )
                stroke(p, x[:split], y[:split], BLUE, 2.1)
                if context is not None:
                    draw_outline(p, self.outline, px, py)
                    draw_predictions(p, data[:, 1:3], self.start_prediction, self.prediction, px, py)
                    draw_endpoints(p, x, y)
                else:
                    p.setPen(QPen(QColor(GREEN), 1.5))
                    p.setBrush(QColor("white"))
                    p.drawEllipse(QPointF(x[0], y[0]), 4, 4)
                    p.setPen(QPen(QColor("white"), 1.7))
                    p.setBrush(QColor(AMBER if split < len(x) else BLUE))
                    p.drawEllipse(QPointF(x[-1], y[-1]), 5, 5)
                p.setBrush(Qt.NoBrush)
            else:
                p.setPen(QPen(QColor(BLUE), 1.8))
                p.drawEllipse(r.center(), 5, 5)
        elif len(self.data):
            if self.limit:
                p.setPen(QPen(QColor(AMBER), 1, Qt.DashLine))
                for y in (py(self.limit), py(-self.limit)):
                    p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y))
            x = px(data[:, 0])
            for col, color in enumerate(self.colors, 1):
                stroke(p, x, py(data[:, col]), color)
        p.setClipping(False)
        if self.plane and self.outline is not None:
            draw_outline_key(p, self.width())
            p.setClipRect(QRectF(0, 18, self.width(), self.height() - 18))
            ticks = [QRectF(2, py(v) - 8, 55, 16) for v in yticks]
            bounds = QRectF(5, 20, self.width() - 10, self.height() - 46)
            draw_interpolation(p, self.outline, px, py, bounds, ticks)
            p.setClipping(False)
        if self.hover and r.contains(self.hover) and len(self.data):
            if self.plane:
                idx = np.argmin((x - self.hover.x()) ** 2 + (y - self.hover.y()) ** 2)
            else:
                idx = np.argmin(abs(x - self.hover.x()))
            t, u, v = data[idx, :3]
            p.setPen(QPen(QColor("#758cad"), 1, Qt.DashLine))
            p.drawLine(QPointF(x[idx], r.top()), QPointF(x[idx], r.bottom()))
            caption = f"{t:.2f}s    {u:+.2f}    {v:+.2f}"
            width = p.fontMetrics().horizontalAdvance(caption) + 16
            b = QRectF(
                min(max(r.left(), x[idx] - width / 2), r.right() - width),
                r.top(),
                width,
                24,
            )
            p.fillRect(b, QColor("#233149"))
            p.setPen(QColor("white"))
            p.drawText(b, Qt.AlignCenter, caption)
