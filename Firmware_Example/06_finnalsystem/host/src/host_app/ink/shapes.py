"""Recognize a single pen stroke in millimetres, independently of odometry."""

from bisect import bisect_left
from copy import copy
from dataclasses import dataclass
from functools import cached_property
from math import atan2, degrees, hypot, isfinite
from numbers import Real

import numpy as np

from basic_xy_host.protocol import arc_position_mm

# Ordered recognition categories, local to the PC.
SHAPE_IDS = ("rectangle", "triangle", "circle")
NAMES = {
    "rectangle": "矩形",
    "triangle": "三角形",
    "circle": "圆形",
    "unknown": "未识别",
}
STAGE_CENTER_MM = 100.0
MIN_SPAN = 15.0
SAMPLES = 128
TIGHT_LOOP_GAP_RATIO = 0.08
OPEN_STROKE = "首尾相距过远"


@dataclass(frozen=True)
class Recognition:
    kind: str
    reason: str
    length: float = 0.0
    gap: float = 0.0
    size_a_mm: float = 0.0
    size_b_mm: float = 0.0
    # In drawing order, relative to the first corner. Closure is implicit.
    vertices_mm: tuple[tuple[float, float], ...] = ()
    clockwise: bool | None = None
    centroid_mm: tuple[float, float] | None = None
    start_angle_deg: float = 0.0

    @cached_property
    def centered_vertices_mm(self):
        """Relative to the area centroid of a triangle or an orthogonal rectangle."""
        if not self.vertices_mm:
            return ()
        x, y = zip(*self.vertices_mm)
        cx, cy = sum(x) / len(x), sum(y) / len(y)
        return tuple((u - cx, v - cy) for u, v in self.vertices_mm)

    @cached_property
    def platform_vertices_mm(self):
        return tuple((STAGE_CENTER_MM + x, STAGE_CENTER_MM + y)
                     for x, y in self.centered_vertices_mm)

    @cached_property
    def interpolation_points_mm(self):
        """Platform coordinates at command precision, with the shared start/end listed once."""
        if self.kind == "circle":
            radius = round(self.size_a_mm * 100) / 100
            point = arc_position_mm(STAGE_CENTER_MM, STAGE_CENTER_MM, radius, self.start_angle_deg)
            return (tuple(round(v, 2) for v in point),)
        return tuple((round(x, 2), round(y, 2)) for x, y in self.platform_vertices_mm)

    @property
    def side_lengths_mm(self):
        v = self.vertices_mm
        return tuple(hypot(x - u, y - w) for (x, y), (u, w) in zip(v, v[1:] + v[:1]))

    @property
    def size_text(self):
        c = self.side_lengths_mm[-1] if self.kind == "triangle" and self.vertices_mm else None
        return format_size(self.kind, self.size_a_mm, self.size_b_mm, c)

    @property
    def direction_text(self):
        if self.clockwise is None:
            return ""
        return "顺时针" if self.clockwise else "逆时针"

    @property
    def name(self):
        return NAMES[self.kind]


def _displayable(value):
    if not isinstance(value, Real) or isinstance(value, bool):
        return False
    try:
        return value > 0 and isfinite(value)
    except OverflowError:
        return False


def format_size(kind, a_mm, b_mm, c_mm=None):
    """Describe a complete fitted contour in millimetres."""
    if not _displayable(a_mm):
        return ""
    if kind == "circle":
        return f"半径 {a_mm:.2f} mm"
    if not _displayable(b_mm):
        return ""
    if kind == "rectangle":
        return f"{a_mm:.2f} × {b_mm:.2f} mm"
    if kind == "triangle" and _displayable(c_mm):
        return f"三边 {a_mm:.2f} / {b_mm:.2f} / {c_mm:.2f} mm"
    return ""


def drawing_error(result):
    """Validate the actual, oriented footprint before enabling confirmation."""
    if result is None:
        return "没有识别结果"
    if result.kind not in SHAPE_IDS:
        return result.reason or "请选取一个闭合图形"
    a, b = result.size_a_mm, result.size_b_mm
    sizes = (a,) if result.kind == "circle" else (a, b)
    if not all(_displayable(v) and v >= 0.20 for v in sizes):
        return "尺寸缺失或过小"
    if result.kind == "circle":
        if a > STAGE_CENTER_MM + 1e-9:
            return "超出工作区，圆半径上限 100 mm"
        if (not isinstance(result.start_angle_deg, Real) or isinstance(result.start_angle_deg, bool)
                or not -180 <= result.start_angle_deg <= 180):
            return "无法确定圆形起笔方位"
        if not isinstance(result.clockwise, bool):
            return "无法确定圆形绘制方向"
        return ""

    vertices = result.vertices_mm
    count = 4 if result.kind == "rectangle" else 3
    if len(vertices) != count or vertices[0] != (0.0, 0.0):
        return "缺少相对起点的有序顶点"
    for i, (x, y) in enumerate(result.platform_vertices_mm):
        if not all(-1e-9 <= v <= 2 * STAGE_CENTER_MM + 1e-9 for v in (x, y)):
            return f"超出工作区，第 {i + 1} 个顶点为 ({x:.3f}, {y:.3f}) mm"
    if min(result.side_lengths_mm) < 0.20:
        return "边长过小"
    return ""


def _norm(v):
    return np.linalg.norm(v, axis=-1)


def _uniform(xy):
    """Remove pauses and sample by distance so speed does not weight the score."""
    s = np.r_[0.0, np.cumsum(_norm(np.diff(xy, axis=0)))]
    keep = np.r_[True, np.diff(s) > 0]
    at = np.linspace(0, s[-1], SAMPLES + 1)
    return np.column_stack([np.interp(at, s[keep], v[keep]) for v in xy.T])


def _directions(p):
    # Treat each displacement as a complex vector. Remove the constant part
    # of the displacement per unit distance when comparing the two lobes.
    z = np.diff(p[:, 0] + 1j * p[:, 1])
    z -= z.mean()
    return np.fft.fft(z / max(np.linalg.norm(z), 1e-9))


def _eight_patterns():
    t = np.linspace(0, 2 * np.pi, 513)
    for ratio in (0.30, 0.48, 0.72):
        xy = np.column_stack((np.sin(t), ratio * np.sin(2 * t)))
        yield _directions(_uniform(xy)).conj()


_EIGHTS = np.array(list(_eight_patterns()))


def _eight(q):
    # Cyclic correlation covers every starting point. Taking its magnitude
    # allows an arbitrary heading. A straight crossover alone is insufficient.
    score = np.abs(np.fft.ifft(_EIGHTS * _directions(q))).max()
    if score < 0.86:
        return False
    # Two distinct portions of the stroke must actually meet or nearly meet.
    # Exclude neighbours and the beginning/end seam.
    a, b = np.triu_indices(len(q), k=SAMPLES // 3)
    apart = b - a <= SAMPLES * 2 // 3
    return _norm(q[a[apart]] - q[b[apart]]).min() < 0.065


def _measured_vertices(q, corners):
    """Measure accepted polygons using the straight middle of each side.

    Smoothing rounds each corner inwards. Intersecting adjacent side lines
    avoids a systematic size loss, especially for triangular tips.
    """
    v = q[corners]
    normals, offsets = [], []
    for start, end in zip(corners, corners[1:] + [corners[0] + len(q)]):
        trim = max(2, (end - start) // 6)
        side = q[np.arange(start + trim, end - trim + 1) % len(q)]
        if len(side) < 2:
            return v
        center = side.mean(axis=0)
        delta = side - center
        _, axes = np.linalg.eigh(delta.T @ delta)
        normal = axes[:, 0]
        normals.append(normal)
        offsets.append(normal @ center)
    try:
        tips = np.array(
            [
                np.linalg.solve([normals[i - 1], n], [offsets[i - 1], offsets[i]])
                for i, n in enumerate(normals)
            ]
        )
        # Keep the original vertices when hand-drawn sides curve too much.
        if _norm(tips - v).max() <= 0.05:
            v = tips
    except np.linalg.LinAlgError:
        pass
    return v


def _ordered_vertices(q, corners):
    """Start at the corner nearest pen-down. Break ties in favour of the preceding one."""
    v = _measured_vertices(q, corners)
    distances = _norm(v - q[0])
    first = int(np.argmin(distances))
    if abs(distances[-1] - distances[0]) < 1e-9 and first == 0:
        first = len(v) - 1
    return np.roll(v, -first, axis=0)


def _rectangle_vertices(v):
    """Fit one orthogonal frame to both pairs of opposite edges, retaining winding."""
    edges = np.roll(v, -1, axis=0) - v
    lengths = _norm(edges).reshape(2, 2).mean(axis=0)
    first, second = edges[:2] - edges[2:]
    sign = 1 if first[0] * second[1] > first[1] * second[0] else -1
    axis = first + sign * np.array([second[1], -second[0]])
    axis /= _norm(axis)
    u = lengths[0] * axis
    w = lengths[1] * sign * np.array([-axis[1], axis[0]])
    return np.array([(0.0, 0.0), u, u + w, w])


def _turn_count(q, cosine):
    """Count distinct turns on the ring, including one split across the seam."""
    chords = np.roll(q, -3, axis=0) - q
    directions = chords / np.maximum(_norm(chords)[:, None], 1e-12)
    turns = np.sum(directions * np.roll(directions, 3, axis=0), axis=1) < cosine
    return np.count_nonzero(turns & ~np.roll(turns, 1))


def _polygon(q, distances, *, closed_corners=None):
    """Split the two ends of a diameter at the largest remaining edge errors."""
    rms_limit = 0.040 if closed_corners is not None else 0.036
    corners = list(np.unravel_index(distances.argmax(), distances.shape))
    for n in range(2, 5):
        corners.sort()
        v = q[corners]
        edges = np.roll(v, -1, axis=0) - v
        lengths = _norm(edges)
        if lengths.min() < 0.13:
            return None
        unit = edges / lengths[:, None]
        side = np.searchsorted(corners, np.arange(len(q)), side="right") - 1
        u = unit[side]
        delta = q - v[side]
        along = np.clip(np.sum(delta * u, axis=1), 0, lengths[side])
        errors = _norm(delta - along[:, None] * u)
        if (n >= 3 and closed_corners in (None, n)
                and np.mean(errors**2) < rms_limit**2 and errors.max() < 0.09):
            if n == 3:
                # A nearly flat return or clipped tip must not become a triangle.
                a, b = v[1:] - v[0]
                if abs(a[0] * b[1] - a[1] * b[0]) < 0.10:
                    return None
                return "triangle", corners
            if n == 4:
                # Reject a rhombus or folded path before orthogonalizing the fit.
                dots = np.sum(unit * np.roll(unit, 1, axis=0), axis=1)
                if np.abs(dots).max() > 0.38:
                    return None
                sides = lengths.reshape(2, 2)
                if (sides.min(axis=0) / sides.max(axis=0)).min() < 0.64:
                    return None
                return "rectangle", corners
        corners.append(int(errors.argmax()))
    return None


def _oval(q, *, rms_limit=0.082):
    center = q.mean(axis=0)
    centered = q - center
    _, axes = np.linalg.eigh(centered.T @ centered)
    uv = centered @ axes
    lo, hi = np.quantile(uv, [0.01, 0.99], axis=0)
    dims = hi - lo
    if dims.min() < 0.18:
        return None
    scaled = (2 * uv - lo - hi) / dims
    error = np.abs(_norm(scaled) - 1)
    if np.mean(error**2) > rms_limit**2 or np.quantile(error, 0.95) > 0.16:
        return None
    # A regular hexagon can pass the radial test. Count separated sharp
    # turns on the distance-sampled path. A narrow ellipse has only two tips.
    if _turn_count(q, 0.84) >= 5:
        return None
    # For an oval the target radius is the mean of the two semi-axis lengths.
    return "circle", (dims.mean() / 2, center + axes @ ((lo + hi) / 2))


def _circle_geometry(points, diameter, oval):
    """Measure round contours on the unsmoothed samples, weighted by distance."""
    q = (points - points[0]) / diameter
    steps = _norm(np.diff(q, axis=0))
    weights = np.r_[0, steps] + np.r_[steps, 0]
    root = np.sqrt(weights)
    # |p|² = 2 p·center + constant. Pauses and dense predictions should not
    # outweigh the rest of the contour merely because they have more samples.
    design = np.column_stack((2 * q, np.ones(len(q))))
    solution, _, rank, _ = np.linalg.lstsq(
        design * root[:, None], np.sum(q * q, axis=1) * root, rcond=None
    )
    radius = _norm(q - solution[:2])
    mean = np.average(radius, weights=weights)
    if rank == 3 and np.average((radius - mean) ** 2, weights=weights) < (0.04 * mean) ** 2:
        return float(mean * diameter), points[0] + solution[:2] * diameter
    oval_radius, center = oval
    return float(oval_radius * diameter), points[0] + center * diameter


def _display_center(center, points, corrected_points=None):
    """Bring an absolute stop-corrected center into the visible pen frame by translation."""
    if corrected_points is None:
        return center
    pen = np.asarray(points)
    analysis = np.asarray(corrected_points)
    lengths = _norm(np.diff(analysis, axis=0))
    weights = np.r_[0, lengths] + np.r_[lengths, 0]
    return center + np.average(pen - analysis, axis=0, weights=weights if weights.any() else None)


def recognize(xy, *, pen_points=None, start_index=0):
    """Fit one contour. Predictions may precede the first measured point at start_index."""
    try:
        p = np.asarray(xy, dtype=float)
    except (TypeError, ValueError, OverflowError):
        return Recognition("unknown", "缺少有效的 XY 轨迹")
    if p.ndim != 2 or p.shape[1] != 2 or len(p) < 2 or not np.isfinite(p).all():
        return Recognition("unknown", "缺少有效的 XY 轨迹")
    with np.errstate(over="ignore", invalid="ignore"):
        length = float(_norm(np.diff(p, axis=0)).sum())
        gap = float(_norm(p[-1] - p[0]))
        span = _norm(np.ptp(p, axis=0))
    if not all(map(isfinite, (length, gap, span))):
        return Recognition("unknown", "XY 轨迹数值超出范围")

    def result(kind, reason="", *, a=0.0, b=0.0, vertices=(), clockwise=None, center=None,
               start_angle_deg=0.0):
        centroid = None if center is None else (float(center[0]), float(center[1]))
        return Recognition(kind, reason, length, gap, float(a), float(b), vertices, clockwise,
                           centroid, start_angle_deg)

    if span < MIN_SPAN:
        return result("unknown", "轨迹太小")
    samples = _uniform(p - p[0])
    q = samples.copy()
    q[1:-1] = (q[:-2] + 2 * q[1:-1] + q[2:]) / 4
    diam = _norm(q[:, None] - q).max()
    if diam < MIN_SPAN:
        return result("unknown", "轨迹太小")
    q /= diam
    travel = _norm(np.diff(q, axis=0)).sum()
    if 2.3 < travel < 4.5 and _eight(q):
        return result("unknown", "请选取一个无交叉的闭合图形")
    if gap > 0.24 * diam:
        return result("unknown", OPEN_STROKE)
    if not 1.8 < travel < 3.8:
        return result("unknown", "请选取单个图形")
    # A small gap can come from a slowly drifting origin. Only the shape
    # descriptor discounts it, after checking the measured gap and travel.
    drift = np.linspace(0, 1, SAMPLES, endpoint=False)[:, None] * q[-1]
    ring = q[:-1] - drift
    distances = _norm(ring[:, None] - ring)
    x, y = (ring - ring.mean(axis=0)).T
    angles = np.unwrap(np.arctan2(y, x))
    if (
        not 5.6 < abs(angles[-1] - angles[0]) < 6.9
        or np.abs(np.diff(angles)).sum() > 7.8
    ):
        return result("unknown", "轨迹有折返或多圈")
    shape = _polygon(ring, distances) or _oval(ring)
    # Retry only an ambiguous, tightly closed single lap. Count both shallow
    # (~16°) and sharp (~33°) turns so a clipped tip cannot create a triangle.
    if shape is None and gap <= TIGHT_LOOP_GAP_RATIO * diam:
        turns = _turn_count(ring, 0.96)
        if turns <= 2:
            shape = _oval(ring, rms_limit=0.090)
        elif turns in (3, 4) and _turn_count(ring, 0.84) == turns:
            shape = _polygon(ring, distances, closed_corners=turns)
    if shape is None:
        return result("unknown", "轮廓不明确")
    # The sign is in physical XY (Y up), independent of the screen's Y axis.
    clockwise = bool(x @ np.roll(y, -1) < y @ np.roll(x, -1))
    kind, geometry = shape
    if kind == "circle":
        radius, center = _circle_geometry(p, diam, geometry)
        # Use the measured pen-down ray, even if the fit also used a predicted prefix.
        # The screen's Y axis is inverted only when painting, never when planning.
        if pen_points is None:
            dx, dy = p[start_index] - center
        else:
            origin = _display_center(center, pen_points, p)
            dx, dy = np.asarray(pen_points[start_index]) - origin
        if hypot(dx, dy) < 1e-9:
            return result("unknown", "起笔位置与圆心重合，请调整起点")
        angle = degrees(atan2(dy, dx))
        # Remove only floating point noise at the axes (including the ±180° seam).
        if abs(angle - 90 * round(angle / 90)) < 1e-9:
            angle = float(90 * round(angle / 90))
            if angle == -180:
                angle = 180.0
        return result(kind, a=radius, clockwise=clockwise, center=center, start_angle_deg=angle)

    # Smoothing is for detecting corners only. Measuring the original sides
    # avoids rotating a short edge or shifting an on-limit vertex off the stage.
    tips = _ordered_vertices(samples[:-1] / diam - drift, geometry)
    relative = _rectangle_vertices(tips) if kind == "rectangle" else tips - tips[0]
    vertices = relative * diam
    lengths = _norm(np.roll(vertices, -1, axis=0) - vertices)
    if kind == "rectangle":
        a, b = sorted(lengths[:2], reverse=True)
    else:
        a, b = lengths[:2]
    offsets = tuple((float(u), float(v)) for u, v in vertices)
    # Orthogonalization of the rectangle preserves the center of its fitted tips.
    center = p[0] + tips.mean(axis=0) * diam
    return result(kind, a=a, b=b, vertices=offsets, clockwise=clockwise, center=center)


@dataclass(frozen=True)
class StandardOutline:
    """A separate drawing layer in pen coordinates, never an odometry sample."""

    centroid_mm: tuple[float, float]
    vertices_mm: tuple[tuple[float, float], ...]
    radius_mm: float = 0.0
    platform_points_mm: tuple[tuple[float, float], ...] = ()
    clockwise: bool | None = None
    start_angle_deg: float = 0.0

    def coordinate_labels(self, compact=False):
        labels = []
        for i, (x, y) in enumerate(self.platform_points_mm):
            tag = f"P{i}" if i else "起/终"
            coord = f"{x:.2f},{y:.2f}" if compact else f"({x:.2f}, {y:.2f})"
            labels.append(f"{tag} {coord}")
        return labels

    @property
    def interpolation_text(self):
        direction = "顺时针" if self.clockwise else "逆时针"
        return f"平台插补坐标 (mm) · {direction}\n" + "\n".join(self.coordinate_labels())


def standard_outline(result, points, corrected_points=None):
    if result.centroid_mm is None or not len(points):
        return None
    cx, cy = _display_center(result.centroid_mm, points, corrected_points)
    vertices = tuple((cx + dx, cy + dy) for dx, dy in result.centered_vertices_mm)
    radius = result.size_a_mm if result.kind == "circle" else 0.0
    return StandardOutline(
        (float(cx), float(cy)), vertices, radius, result.interpolation_points_mm,
        result.clockwise, result.start_angle_deg,
    )


def pen_metrics(points):
    """Length and end gap of the visible pen trace, in millimetres."""
    if len(points) < 2:
        return 0.0, 0.0
    xy = np.asarray(points, dtype=float)
    return float(_norm(np.diff(xy, axis=0)).sum()), float(_norm(xy[-1] - xy[0]))


def _plot_rows(times, points, start):
    t = np.asarray(times, dtype=float) - start
    rows = np.column_stack((t, np.asarray(points, dtype=float).reshape(-1, 2)))
    rows.setflags(write=False)
    return rows


@dataclass
class Stroke:
    result: Recognition
    points: list
    start: float
    end: float
    loop: bool = False
    times: list | None = None
    corrected: bool = False
    # Optional, time-aligned input for classification and sizing only.
    corrected_points: list | None = None
    # Each forecast starts just beyond its measured anchor and goes outwards.
    # Neither contributes measured samples, timestamps or odometry.
    predicted_points: list | None = None
    predicted_start_points: list | None = None

    @property
    def has_prediction(self):
        return bool(self.predicted_start_points or self.predicted_points)

    @cached_property
    def outline(self):
        return standard_outline(self.result, self.points, self.corrected_points if self.corrected else None)

    @cached_property
    def pen_metrics(self):
        return pen_metrics(self.points)

    @cached_property
    def plot_rows(self):
        """Freeze the whole stroke once. Only timestamps are relative to pen-down."""
        if self.times is None or len(self.times) != len(self.points):
            raise ValueError("本轮轨迹与时间戳数量不一致")
        return _plot_rows(self.times, self.points, self.start)


def manual_path(samples):
    """Choose the classifier input once per stroke. Never overwrite pen positions."""
    pen = [(p.pen_x, p.pen_y) for p in samples]
    if len(samples) < 2 or any(
        getattr(p, "pen_state", None) != "locked" for p in (samples[0], samples[-1])
    ):
        return pen, False
    # Plane revises x/y only after a confirmed stop. Its correction enforces
    # zero *velocity* at rest, and never pulls the endpoint to the start.
    # A long pause between legs should not disqualify two short movements.
    first = 0
    start = None
    for i, p in enumerate(samples):
        t = p.t - getattr(p, "clock_lag_s", 0)
        if getattr(p, "pen_state", None) == "locked":
            first, start = i, t
        elif i - first > 6000 or t - start > 15:
            return pen, False
    short = [(p.x, p.y) for p in samples]
    pen_length = _norm(np.diff(pen, axis=0)).sum()
    short_length = _norm(np.diff(short, axis=0)).sum()
    # As in the replay verifier, reject a divergent estimate. Do not try
    # alternative subloops simply because the complete stroke was rejected.
    if pen_length and 0.65 * pen_length <= short_length <= 1.5 * pen_length:
        return short, True
    return pen, False


class ManualStrokeTracker:
    """Collect exactly one button-delimited interval without changing odometry."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.drawing = False
        self.samples = []
        self.points = []
        self.origin = None
        self.completed = None

    @property
    def result(self):
        return self.completed.result if self.completed else None

    def begin(self, point=None):
        self.reset()
        self.drawing = True
        if point is not None:
            self.feed(point)

    def feed(self, point):
        if self.drawing:
            # The pen estimate is causal. Capture it now, relative to pen-down.
            # Only the recognition estimator may revise past samples at rest.
            if self.origin is None:
                self.origin = (point.pen_x, point.pen_y)
            self.points.append((point.pen_x - self.origin[0], point.pen_y - self.origin[1]))
            self.samples.append(point)

    def plot_rows(self):
        """The entire current stroke, independent of the rolling IMU history."""
        if self.completed is not None:
            return self.completed.plot_rows
        start = self.samples[0].t if self.samples else 0.0
        return _plot_rows([p.t for p in self.samples], self.points, start)

    def finish(self):
        if not self.drawing:
            return None
        self.drawing = False
        if not self.samples:
            return None
        # A subsequent stop can still alter live history. Freeze this round
        # before classifying, so review always sees exactly the captured data.
        self.samples = [copy(p) for p in self.samples]
        times = [p.t for p in self.samples]
        analysis, corrected = manual_path(self.samples)
        result = recognize(analysis, pen_points=self.points) if corrected else recognize(self.points)
        self.completed = Stroke(
            result, self.points.copy(), times[0], times[-1],
            times=times, corrected=corrected, corrected_points=analysis if corrected else None,
        )
        return self.completed


def _recent_loop(times, points):
    """Look for a return to a previous location during continuous drawing."""
    # Bound the search even on long recordings. Suppress very short turns
    # and use the closest approach in each group, never every possible slice.
    first = bisect_left(times, times[-1] - 12)
    limit = bisect_left(times, times[-1] - 0.55) - first
    if limit <= 0:
        return None
    path = np.asarray(points[first:])
    travel = np.cumsum(_norm(np.diff(path, axis=0))[::-1])[::-1][:limit]
    gap = _norm(path[:limit] - path[-1])
    near = np.flatnonzero((travel >= 65) & (gap < 0.047 * travel))
    if not len(near):
        return None
    groups = np.split(near, np.flatnonzero(np.diff(near) > 1) + 1)
    for group in groups[-2:][::-1]:
        i = group[gap[group].argmin()]
        size = _norm(np.ptp(path[i:], axis=0))
        if size < 25 or not 1.72 * size < travel[i] < 3.6 * size:
            continue
        result = recognize(path[i:])
        if result.kind in SHAPE_IDS:
            k = first + i
            return Stroke(
                result, points[k:], times[k], times[-1], loop=True, times=times[k:]
            )
    return None


def _repeated_arc(points, loop):
    """Compare the incoming arc to the last third of the proposed circular lap."""
    seam = len(points) - len(loop.points)
    if seam < 1:
        return False
    distance = loop.result.length / 3
    vectors = []
    for path in (points[: seam + 1], loop.points):
        backward = np.asarray(path)[::-1]
        travel = np.r_[0.0, np.cumsum(_norm(np.diff(backward, axis=0)))]
        if travel[-1] < distance:
            return False
        offset = backward - backward[0]
        vectors.append(np.array([np.interp(distance, travel, v) for v in offset.T]))
    # A single sweep can cross its own tail after damping. The previous
    # approach must at least come from the same side as the candidate lap.
    return _norm(vectors[0] - vectors[1]) <= 0.25 * loop.result.length


class StrokeTracker:
    """Group consecutive XY samples without feeding any state back into Plane."""

    pause = 0.9

    def __init__(self):
        self.auto = True
        self.reset()

    def reset(self):
        self.last = self.completed = None
        self._clear_stroke()

    @property
    def result(self):
        return self.completed.result if self.completed else None

    def _clear_stroke(self):
        self.manual = self.drawing = False
        self.points = []
        self.times = []
        self.anchor = self.loop = self.candidate = None
        self.next_check = 0.0

    def set_auto(self, enabled):
        self.auto = enabled
        if not self.manual:
            self._clear_stroke()

    def begin(self):
        self._clear_stroke()
        self.manual = True
        if self.last is not None:
            self._start(self.last)

    def _start(self, sample):
        self.anchor = sample
        self.times = [sample[0]]
        self.next_check = sample[0] + 0.55
        self.points = [sample[1:]]

    def _check_loop(self, t):
        if self.loop and t - self.loop.end > 3:
            self.loop = None
        if t < self.next_check:
            return
        self.next_check = t + 0.16
        prev, self.candidate = self.candidate, _recent_loop(self.times, self.points)
        # During another lap the nearest matching point moves forward too.
        # A slow approach to the first corner can look closed on several
        # successive checks. Wait for the pause to measure that last edge.
        if (
            prev
            and self.candidate
            and prev.result.kind == self.candidate.result.kind
            and prev.start < self.candidate.start < prev.end
            and t - prev.end < 0.5
        ):
            self.loop = self.candidate

    def feed(self, point):
        previous = self.last
        self.last = (point.t, point.pen_x, point.pen_y)
        if not (self.auto or self.manual):
            return
        xy = self.last[1:]
        if not self.points:
            if not self.manual and (previous is None or xy == previous[1:]):
                return
            self._start(previous or self.last)
        if xy != self.points[-1]:
            # Bound memory even if an operator leaves a manual stroke open.
            if len(self.points) >= 18000:
                self.points = self.points[::2] + self.points[-1:]
                self.times = self.times[::2] + self.times[-1:]
            self.points.append(xy)
            self.times.append(point.t)
        if self.manual:
            return
        t, x, y = self.anchor
        if hypot(xy[0] - x, xy[1] - y) >= 1:
            self.anchor = self.last
            x0, y0 = self.points[0]
            self.drawing |= hypot(xy[0] - x0, xy[1] - y0) >= 4
            if self.drawing:
                self._check_loop(point.t)
        elif point.t - t >= self.pause:
            return self.finish()

    def finish(self):
        if self.manual or self.drawing:
            stroke = self._classify()
            # Tiny movements while holding the device should not erase the
            # previous drawing. A manually delimited stroke always gets feedback.
            if stroke.result.kind == "unknown" and self.loop:
                self.completed = self.loop
            elif self.manual or stroke.result.length >= MIN_SPAN:
                self.completed = stroke
        self._clear_stroke()

    def _classify(self):
        start = self.times[0] if self.times else 0
        end = self.times[-1] if self.times else start
        if self.manual and self.last:
            end = self.last[0]
        return Stroke(recognize(self.points), self.points, start, end, times=self.times)


class OneShotTracker(StrokeTracker):
    """Return an accepted stroke just once. Clearing partial data never rearms it."""

    def __init__(self, allowed=None):
        self.allowed = None if allowed is None else frozenset(allowed)
        # A new origin invalidates stroke coordinates, but the accepted
        # classification still belongs to this round until explicit restart.
        self.locked_result = None
        super().__init__()

    @property
    def locked(self):
        return self.locked_result is not None

    def restart(self, point=None):
        self.reset()
        self.locked_result = None
        if point is not None:
            self.last = (point.t, point.pen_x, point.pen_y)
        if not self.auto:
            self.begin()

    def _clear_stroke(self):
        super()._clear_stroke()
        self._samples = []
        self._damped = False

    def feed(self, point):
        if self.locked:
            return
        if self.auto and not self.manual and self.last is not None:
            _, x, y = self.last
            if self.points or (point.pen_x, point.pen_y) != (x, y):
                state = getattr(point, "pen_state", None)
                self._damped |= state == "continuous"
                # Plane updates x/y in place at rest. Keep references only for
                # short automatic strokes, never a second copy of the IMU log.
                if self._samples is not None and state is not None:
                    if len(self._samples) >= 6000 or (
                        self._samples and point.t - self._samples[0].t > 15
                    ):
                        self._samples = None
                    else:
                        self._samples.append(point)
        accepted = super().feed(point)
        if self.loop:
            # A damped sweep can curl back through itself before the hand
            # stops. Require sustained travel into another lap for early lock.
            if (
                self._damped
                and self.loop.result.kind == "circle"
                and not _repeated_arc(self.points, self.loop)
            ):
                self.loop = None
                return
            # Two successive checks already agreed on this lap. A later lap
            # in the same IMU batch must not replace it.
            self.completed = self.loop
            self._clear_stroke()
            return self._lock_completed()
        return accepted

    def _classify(self):
        stroke = super()._classify()
        if self.manual or not self._samples:
            return stroke
        # Only revisit a closure failure or a damped circle. Explicit
        # rejections (e.g. self-intersections) must survive the second pass.
        if stroke.result.reason != OPEN_STROKE and not (
            self._damped and stroke.result.kind == "circle"
        ):
            return stroke
        # A brief tremor may unlock the IMU again during the pen pause.
        # Stop at the last confirmed rest after the last substantial motion.
        stop = next(
            (p.t for p in reversed(self._samples) if p.pen_state == "locked"), None
        )
        if stop is None or stop < self.anchor[0]:
            return stroke
        end = min(stop, stroke.end)
        samples = [p for p in self._samples if p.t <= end]
        corrected = [(p.x, p.y) for p in samples]
        check = recognize(corrected)
        if (
            not 0.65 * stroke.result.length
            <= check.length
            <= 1.5 * stroke.result.length
        ):
            return stroke
        if stroke.result.kind == "circle":
            if check.gap > 0.25 * check.length:
                stroke.result = Recognition(
                    "unknown", "圆弧未闭合", stroke.result.length, stroke.result.gap
                )
            return stroke
        if check.kind in SHAPE_IDS:
            return Stroke(
                check,
                corrected,
                samples[0].t,
                samples[-1].t,
                times=[p.t for p in samples],
                corrected=True,
            )
        return stroke

    def finish(self):
        if not self.locked:
            super().finish()
            return self._lock_completed()

    def _lock_completed(self):
        if not self.completed:
            return
        kind = self.completed.result.kind
        if kind == "unknown" or (self.allowed is not None and kind not in self.allowed):
            return
        self.locked_result = self.completed.result
        return self.completed
