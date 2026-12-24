"""Bounded outward forecasts at the measured ends of a reviewed stroke."""

from dataclasses import dataclass, replace

import numpy as np

from .shapes import MIN_SPAN


@dataclass(frozen=True)
class TailPrediction:
    # The first point is the measured anchor. Only the following points are estimates.
    path: np.ndarray
    length: float
    kind: str
    preview_only: bool = False

    def portion(self, percent):
        """Choose an endpoint by travelled distance, without inventing timestamps."""
        index = round(min(100, max(0, percent)) * (len(self.path) - 1) / 100)
        return self.path[1:index + 1]


def _straight(tail, target, preview_length=None):
    # Fit position versus arc length. The last sample stays fixed.
    steps = np.linspace(-1, 0, len(tail))
    axis = (steps - steps.mean()) @ tail
    norm = np.linalg.norm(axis)
    if norm < 1e-10:
        return None
    axis /= norm
    along = tail @ axis
    distance = target @ axis if preview_length is None else preview_length
    deviation = np.linalg.norm(tail - along[:, None] * axis, axis=1)
    if distance <= 0 or along[0] >= 0 or deviation.max() > -0.045 * along[0]:
        return None
    return TailPrediction(np.linspace(0, distance, 101)[:, None] * axis, distance, "直线")


def _curved(tail, target, diameter, preview_length=None):
    # Fit a local circle through the measured endpoint. The selected start is
    # only used to stop the extrapolation, never to determine the curvature.
    fit = tail / diameter
    center, _, rank, _ = np.linalg.lstsq(2 * fit, np.sum(fit * fit, axis=1), rcond=None)
    radius = np.linalg.norm(center)
    if rank != 2 or not 0.18 < radius < 1.6:
        return None
    radial = fit - center
    residual = np.linalg.norm(radial, axis=1) - radius
    if np.sqrt(np.mean(residual**2)) > 0.013:
        return None
    angles = np.unwrap(np.arctan2(radial[:, 1], radial[:, 0]))
    turn = angles[-1] - angles[0]
    if abs(turn) < 0.45 or np.abs(np.diff(angles)).sum() > 1.2 * abs(turn):
        return None
    if preview_length is None:
        x, y = target / diameter - center
        delta = (np.arctan2(y, x) - angles[-1] + np.pi) % (2 * np.pi) - np.pi
        if delta * turn <= 0 or abs(delta) > np.deg2rad(60):
            return None
    else:
        delta = np.copysign(preview_length / (radius * diameter), turn)
    theta = angles[-1] + np.linspace(0, delta, 101)
    path = (center + radius * np.column_stack((np.cos(theta), np.sin(theta)))) * diameter
    return TailPrediction(path, abs(delta) * radius * diameter, "圆弧")


def _sample_path(points):
    """Both ends use the same distance samples and the same extension budget."""
    xy = np.asarray(points, dtype=float)
    if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 4 or not np.isfinite(xy).all():
        return None, "有效采样不足"
    with np.errstate(over="ignore", invalid="ignore"):
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    length = s[-1]
    if not np.isfinite(length) or length < MIN_SPAN:
        return None, "轨迹太短"
    # Uniform distance samples prevent pauses at pen-up from erasing the trend.
    keep = np.r_[True, np.diff(s) > 0]
    at = np.linspace(0, length, 101)
    q = np.column_stack([np.interp(at, s[keep], v[keep]) for v in xy.T])
    diameter = np.linalg.norm(q[::2, None] - q[None, ::2], axis=2).max()
    gap = np.linalg.norm(q[0] - q[-1])
    if diameter < MIN_SPAN:
        return None, "轨迹太小"
    if gap < 0.025 * diameter:
        return None, "间距很小，无需预测"
    # The completed contour must still fit the single-lap travel bound.
    limit = min(0.16 * length, 0.47 * diameter, 3.8 * diameter - length)
    if gap > limit or not 1.65 * diameter < length < 3.8 * diameter:
        limit = 0.0
    return (q, length, diameter, gap, limit), ""


def _one_end(samples, length, diameter, gap, limit, show_trend):
    anchor = samples[-1]
    q = samples - anchor
    model = None
    hint = "选段缺口过大或有多圈"
    if limit:
        # A short last side may start inside the wider window, just after a corner.
        candidates = (_straight(q[-11:], q[0]), _straight(q[-8:], q[0]),
                      _curved(q[-24:], q[0], diameter), _straight(q[-5:], q[0]))
        for candidate in candidates:
            if candidate is None or candidate.length > limit:
                continue
            if np.linalg.norm(candidate.path[-1] - q[0]) <= min(0.07 * diameter, 0.30 * gap):
                model = candidate
                break
        hint = "末段走势无法接近起点"

    preview_only = model is None
    if preview_only:
        if not show_trend:
            return None, hint
        # A distant start must not pull a preview towards itself. Project a
        # short distance along the measured direction, without authorizing a fit.
        distance = min(0.08 * length, 0.10 * diameter, gap)
        model = (_curved(q[-24:], q[0], diameter, distance)
                 or _straight(q[-8:], q[0], distance)
                 or _straight(q[-5:], q[0], distance))
        if model is None:
            return None, hint
    path = model.path + anchor
    path[0] = anchor
    path.setflags(write=False)
    return TailPrediction(path, model.length, model.kind, preview_only), hint if preview_only else ""


def predict_tail(points, *, show_trend=False):
    """Single-ended forecast for callers that need only the end of a stroke."""
    sampled, hint = _sample_path(points)
    if sampled is None:
        return None, hint
    return _one_end(*sampled, show_trend)


def _half(model):
    # Resample the first half so the slider has the same resolution at both ends.
    indices = np.arange(len(model.path))
    path = np.column_stack([np.interp(indices / 2, indices, axis) for axis in model.path.T])
    path.setflags(write=False)
    return replace(model, path=path, length=model.length / 2)


def _corner(before, after, limit):
    """Two measured straight sides may meet at a missing polygon vertex."""
    if before.kind != "直线" or after.kind != "直线":
        return None
    u, v = ((m.path[-1] - m.path[0]) / m.length for m in (before, after))
    if abs(u @ v) > 0.75:
        return None
    delta = after.path[0] - before.path[0]
    a, b = np.linalg.solve(np.column_stack((u, -v)), delta)
    if min(a, b) <= 1e-6 or a + b > limit:
        return None
    corner = before.path[0] + a * u

    def extend(model, length):
        path = np.linspace(model.path[0], corner, 101)
        path.setflags(write=False)
        return TailPrediction(path, length, "直线")

    return extend(before, a), extend(after, b)


def predict_ends(points):
    """Estimate away from each anchor. Only mutually consistent portions may join."""
    sampled, hint = _sample_path(points)
    if sampled is None:
        return None, None, hint
    q, length, diameter, gap, limit = sampled
    before, start_hint = _one_end(q[::-1], length, diameter, gap, limit, True)
    after, end_hint = _one_end(q, length, diameter, gap, limit, True)
    if limit and before is not None and after is not None:
        corner = _corner(before, after, limit)
        if corner is not None:
            return corner[0], corner[1], ""
        if not before.preview_only and not after.preview_only:
            # Both directions can cover the gap. Split it once, without
            # traversing it twice or forcing the forecast tips to coincide.
            left, right = _half(before), _half(after)
            mismatch = np.linalg.norm(left.path[-1] - right.path[-1])
            if mismatch <= min(0.07 * diameter, 0.30 * gap):
                return left, right, ""
            return (replace(left, preview_only=True), replace(right, preview_only=True),
                    "两端走势不一致，仅预览")
    # If only one direction reaches the opposite anchor, the other side
    # remains a visual guide and is never appended to the recognized contour.
    if any(model is not None and not model.preview_only for model in (before, after)):
        return before, after, ""
    return before, after, end_hint or start_hint
