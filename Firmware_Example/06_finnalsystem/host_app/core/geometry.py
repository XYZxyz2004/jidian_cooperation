"""几何图元智能识别、纯 NumPy 三次 B 样条平滑、参数化预设轨迹生成与 G-Code 解析器。

零外部科学计算库强依赖（仅使用标准库 + NumPy），完美避免运行环境缺少 SciPy 导致崩溃：
- 模式四识别图元：直线(SVD)、矩形(旋转卡壳+三重防误判)、三角形(RDP角点+弦偏离)、
  标准圆(Kasa初值 + Gauss-Newton非线性几何精修)、椭圆(Fitzgibbon直接最小二乘)、自由曲线兜底；
- 曲线平滑插补：均匀三次 B 样条曲线（Uniform Cubic B-Spline，支持开曲线钳位与闭曲线周期闭合）
  + Catmull-Rom 三次样条；
- 模式五预设轨迹库：标准圆、矩形、正多边形、五角星、阿基米德螺旋线、利萨如 8 字曲线、蛇形光栅扫描，
  以及 G00/G01/G02/G03 简易数控 G 代码脚本解析器。
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Optional, Sequence

import numpy as np

from ..config import ElectronicFenceConfig, RecognitionThresholds

Point2D = tuple[float, float]


# ===========================================================================
# 基础折线几何工具
# ===========================================================================
def polyline_length(pts: Sequence[Point2D]) -> float:
    return float(sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])))


def dedupe_points(pts: Sequence[Point2D], eps: float = 0.03) -> list[Point2D]:
    out: list[Point2D] = []
    for x, y in pts:
        if not out or math.hypot(x - out[-1][0], y - out[-1][1]) > eps:
            out.append((float(x), float(y)))
    return out


def resample_by_arclength(pts: Sequence[Point2D], step_mm: float = 0.8) -> list[Point2D]:
    clean = dedupe_points(pts, 1e-6)
    if len(clean) < 2 or step_mm <= 0:
        return list(clean)
    out: list[Point2D] = [clean[0]]
    carry = 0.0
    for (x0, y0), (x1, y1) in zip(clean, clean[1:]):
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len < 1e-9:
            continue
        t = step_mm - carry
        while t <= seg_len:
            k = t / seg_len
            out.append((x0 + (x1 - x0) * k, y0 + (y1 - y0) * k))
            t += step_mm
        carry = seg_len - (t - step_mm)
    if math.hypot(out[-1][0] - clean[-1][0], out[-1][1] - clean[-1][1]) > step_mm * 0.25:
        out.append(clean[-1])
    return out


def rdp_simplify(pts: Sequence[Point2D], eps: float = 2.5) -> list[Point2D]:
    """Ramer-Douglas-Peucker 折线特征点提取。"""
    if len(pts) < 3:
        return list(pts)
    arr = np.asarray(pts, dtype=float)
    keep = np.zeros(len(arr), dtype=bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(arr) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = arr[i], arr[j]
        ab = b - a
        norm = float(np.hypot(ab[0], ab[1]))
        sub = arr[i + 1:j] - a
        if norm < 1e-9:
            dists = np.hypot(sub[:, 0], sub[:, 1])
        else:
            dists = np.abs(ab[0] * sub[:, 1] - ab[1] * sub[:, 0]) / norm
        rel_idx = int(np.argmax(dists))
        if float(dists[rel_idx]) > eps:
            split = i + 1 + rel_idx
            keep[split] = True
            stack.append((i, split))
            stack.append((split, j))
    return [(float(p[0]), float(p[1])) for p in arr[keep]]


def moving_average_smooth(pts: Sequence[Point2D], window: int = 5, closed: bool = False) -> list[Point2D]:
    n = len(pts)
    if n < 4 or window < 3:
        return list(pts)
    w = min(window, n if n % 2 == 1 else n - 1)
    if w % 2 == 0:
        w -= 1
    if w < 3:
        return list(pts)
    arr = np.asarray(pts, dtype=float)
    pad = w // 2
    kernel = np.ones(w, dtype=float) / w
    if closed:
        core = arr[:-1] if math.hypot(*(arr[0] - arr[-1])) < 1e-3 and len(arr) > 4 else arr
        padded = np.vstack([core[-pad:], core, core[:pad]])
        sx = np.convolve(padded[:, 0], kernel, mode="valid")
        sy = np.convolve(padded[:, 1], kernel, mode="valid")
        res = [(float(x), float(y)) for x, y in zip(sx, sy)]
        res.append(res[0])
        return res
    padded = np.vstack([np.repeat(arr[:1], pad, axis=0), arr, np.repeat(arr[-1:], pad, axis=0)])
    sx = np.convolve(padded[:, 0], kernel, mode="valid")
    sy = np.convolve(padded[:, 1], kernel, mode="valid")
    out = np.column_stack([sx, sy])
    out[0], out[-1] = arr[0], arr[-1]
    return [(float(x), float(y)) for x, y in out]


def polygon_area(pts: Sequence[Point2D]) -> float:
    if len(pts) < 3:
        return 0.0
    arr = np.asarray(pts, dtype=float)
    x, y = arr[:, 0], arr[:, 1]
    return float(abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))) * 0.5)


def centroid_2d(pts: Sequence[Point2D]) -> Point2D:
    arr = np.asarray(pts, dtype=float)
    return float(arr[:, 0].mean()), float(arr[:, 1].mean())


def chord_deviation_ratio(seg: Sequence[Point2D]) -> float:
    if len(seg) < 3:
        return 0.0
    arr = np.asarray(seg, dtype=float)
    a, b = arr[0], arr[-1]
    ab = b - a
    chord = float(np.hypot(ab[0], ab[1]))
    if chord < 1e-6:
        return 0.0
    normal = np.array([-ab[1], ab[0]]) / chord
    dev = np.abs((arr - a) @ normal)
    return float(dev.max() / chord)


# ===========================================================================
# 纯 NumPy 均匀三次 B 样条平滑（Uniform Cubic B-Spline）与 Catmull-Rom 样条
# ===========================================================================
_BSPLINE_M = (1.0 / 6.0) * np.array(
    [
        [-1.0, 3.0, -3.0, 1.0],
        [3.0, -6.0, 3.0, 0.0],
        [-3.0, 0.0, 3.0, 0.0],
        [1.0, 4.0, 1.0, 0.0],
    ],
    dtype=float,
)


def smooth_cubic_bspline(
    pts: Sequence[Point2D],
    closed: bool = False,
    smooth_strength: float = 20.0,
    total_samples: int = 220,
) -> list[Point2D]:
    """纯 NumPy 均匀三次 B 样条平滑器。

    smooth_strength (0..100)：通过自适应控制点间距抽稀实现多尺度 B 样条逼近，
    0 表示精细贴合原曲线，100 表示强力大跨度光顺去抖。
    """
    clean = dedupe_points(pts, 0.05)
    if len(clean) < 4:
        return list(clean)

    strength = max(0.0, min(100.0, smooth_strength))
    if strength < 1.0:
        return resample_by_arclength(clean, max(0.8, polyline_length(clean) / max(40, total_samples)))

    length = polyline_length(clean)
    # 平滑强度越高，控制点间距越大，滤除高频手抖能力越强
    ctrl_step = max(1.2, (0.8 + (strength / 100.0) * 10.0) * min(1.5, max(0.5, length / 120.0)))
    ctrl = resample_by_arclength(clean, ctrl_step)
    if closed and len(ctrl) >= 4 and math.hypot(ctrl[0][0] - ctrl[-1][0], ctrl[0][1] - ctrl[-1][1]) < ctrl_step * 1.2:
        ctrl = ctrl[:-1]
    if len(ctrl) < 4:
        ctrl = clean

    P = np.asarray(ctrl, dtype=float)
    n = len(P)
    if closed:
        # 周期闭合三次 B 样条：首尾循环补 3 个控制点
        P_ext = np.vstack([P[-1:], P, P[:2]])
        num_spans = n
    else:
        # 钳位开放三次 B 样条：首尾各重复 2 次保证起止端点精确经过首末点
        P_ext = np.vstack([P[0:1], P[0:1], P, P[-1:], P[-1:]])
        num_spans = len(P_ext) - 3

    samples_per_span = max(3, int(math.ceil(total_samples / max(1, num_spans))))
    t_vec = np.linspace(0.0, 1.0, samples_per_span, endpoint=False)
    T = np.column_stack([t_vec ** 3, t_vec ** 2, t_vec, np.ones_like(t_vec)])
    basis = T @ _BSPLINE_M  # (samples_per_span, 4)

    out_pts: list[Point2D] = []
    for i in range(num_spans):
        G = P_ext[i:i + 4]  # (4, 2)
        seg = basis @ G
        for x, y in seg:
            out_pts.append((float(x), float(y)))

    if closed and out_pts:
        out_pts.append(out_pts[0])
    elif not closed:
        out_pts.append((float(P[-1, 0]), float(P[-1, 1])))
    return out_pts


def transform_points(
    pts: Sequence[Point2D],
    scale: float = 1.0,
    rotate_deg: float = 0.0,
    dx: float = 0.0,
    dy: float = 0.0,
    pivot: Optional[Point2D] = None,
) -> list[Point2D]:
    if not pts:
        return []
    arr = np.asarray(pts, dtype=float)
    px, py = pivot if pivot is not None else centroid_2d(pts)
    rad = math.radians(rotate_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    sx = (arr[:, 0] - px) * scale
    sy = (arr[:, 1] - py) * scale
    rx = sx * ca - sy * sa + px + dx
    ry = sx * sa + sy * ca + py + dy
    return [(float(x), float(y)) for x, y in zip(rx, ry)]


# ===========================================================================
# 几何拟合与多图元识别（直线 / 矩形 / 三角形 / 圆 / 椭圆 / 自由曲线）
# ===========================================================================
def sample_circle(center: Point2D, radius: float, n: int = 160, start_deg: float = 0.0, ccw: bool = True) -> list[Point2D]:
    span = 360.0 if ccw else -360.0
    return [
        (
            center[0] + radius * math.cos(math.radians(start_deg + span * i / n)),
            center[1] + radius * math.sin(math.radians(start_deg + span * i / n)),
        )
        for i in range(n + 1)
    ]


def sample_arc(center: Point2D, radius: float, a0_deg: float, a1_deg: float, cw: bool, n: int = 72) -> list[Point2D]:
    span = (a0_deg - a1_deg) if cw else (a1_deg - a0_deg)
    span %= 360.0
    if span < 1e-4:
        span = 180.0
    signed = -span if cw else span
    return [
        (
            center[0] + radius * math.cos(math.radians(a0_deg + signed * i / n)),
            center[1] + radius * math.sin(math.radians(a0_deg + signed * i / n)),
        )
        for i in range(n + 1)
    ]


def sample_rect(center: Point2D, width: float, height: float, angle_deg: float = 0.0) -> list[Point2D]:
    rad = math.radians(angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    hw, hh = width * 0.5, height * 0.5
    local = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh), (-hw, -hh)]
    return [(center[0] + x * ca - y * sa, center[1] + x * sa + y * ca) for x, y in local]


def sample_ellipse(center: Point2D, major: float, minor: float, angle_deg: float = 0.0, n: int = 160) -> list[Point2D]:
    rad = math.radians(angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    out: list[Point2D] = []
    for i in range(n + 1):
        th = 2.0 * math.pi * i / n
        lx, ly = major * math.cos(th), minor * math.sin(th)
        out.append((center[0] + lx * ca - ly * sa, center[1] + lx * sa + ly * ca))
    return out


def _fit_line_svd(pts: Sequence[Point2D]) -> dict:
    arr = np.asarray(pts, dtype=float)
    c = arr.mean(axis=0)
    _, _, vt = np.linalg.svd(arr - c, full_matrices=False)
    d = vt[0]
    proj = (arr - c) @ d
    # 保证方向与笔画起止方向一致
    if float((arr[-1] - arr[0]) @ d) < 0:
        d = -d
        proj = -proj
    p0 = c + d * proj.min()
    p1 = c + d * proj.max()
    ortho = np.abs((arr - c) @ np.array([-d[1], d[0]]))
    rms = float(np.sqrt(np.mean(ortho ** 2)))
    length = float(proj.max() - proj.min())
    return {
        "p0": (float(p0[0]), float(p0[1])),
        "p1": (float(p1[0]), float(p1[1])),
        "length": length,
        "rms": rms,
        "angle_deg": float(math.degrees(math.atan2(d[1], d[0]))),
    }


def _fit_circle_gauss_newton(pts: Sequence[Point2D]) -> dict:
    """Kasa 代数圆初值 + 纯 NumPy Gauss-Newton 几何距离最小二乘精修。"""
    arr = np.asarray(pts, dtype=float)
    x, y = arr[:, 0], arr[:, 1]
    A = np.column_stack([2.0 * x, 2.0 * y, np.ones_like(x)])
    b = x * x + y * y
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy = float(sol[0]), float(sol[1])
    r = math.sqrt(max(1e-6, float(sol[2]) + cx * cx + cy * cy))

    # Gauss-Newton 阻尼几何精修 12 步：最小化 sum((sqrt((x-cx)^2+(y-cy)^2) - r)^2)
    for _ in range(12):
        dx = x - cx
        dy = y - cy
        dist = np.hypot(dx, dy)
        valid = dist > 1e-6
        if not np.all(valid):
            break
        resid = dist - r
        J = np.column_stack([-dx / dist, -dy / dist, -np.ones_like(dist)])
        try:
            step, *_ = np.linalg.lstsq(J, -resid, rcond=None)
        except np.linalg.LinAlgError:
            break
        cx += float(step[0]) * 0.8
        cy += float(step[1]) * 0.8
        r = abs(r + float(step[2]) * 0.8)
        if float(np.linalg.norm(step)) < 1e-5:
            break

    dist = np.hypot(x - cx, y - cy)
    rms = float(np.sqrt(np.mean((dist - r) ** 2)))
    ang_deg = np.degrees(np.arctan2(y - cy, x - cx))
    unwrapped = np.rad2deg(np.unwrap(np.radians(ang_deg)))
    cover_deg = float(unwrapped.max() - unwrapped.min())
    ccw = bool(unwrapped[-1] >= unwrapped[0])
    closure = float(math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) / max(r, 1e-6))
    return {
        "center": (cx, cy),
        "radius": r,
        "rms": rms,
        "rms_ratio": rms / max(r, 1e-6),
        "cover_deg": cover_deg,
        "ccw": ccw,
        "closure": closure,
        "start_deg": float(unwrapped[0]),
    }


def _min_area_bounding_rect(pts: Sequence[Point2D]) -> dict:
    """凸包 + 旋转卡壳求最小外接矩形。"""
    arr = np.asarray(pts, dtype=float)
    uniq = sorted(set(map(tuple, np.round(arr, 5))))
    if len(uniq) < 4:
        return {"valid": False}

    def cross(o: Point2D, a: Point2D, b: Point2D) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[Point2D] = []
    for p in uniq:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[Point2D] = []
    for p in reversed(uniq):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = np.asarray(lower[:-1] + upper[:-1], dtype=float)
    if len(hull) < 3:
        return {"valid": False}

    best = None
    for i in range(len(hull)):
        p0, p1 = hull[i], hull[(i + 1) % len(hull)]
        ang = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        ca, sa = math.cos(-ang), math.sin(-ang)
        R = np.array([[ca, -sa], [sa, ca]])
        rot = hull @ R.T
        w = float(rot[:, 0].max() - rot[:, 0].min())
        h = float(rot[:, 1].max() - rot[:, 1].min())
        area = w * h
        if best is None or area < best[0]:
            cx_r = float((rot[:, 0].max() + rot[:, 0].min()) * 0.5)
            cy_r = float((rot[:, 1].max() + rot[:, 1].min()) * 0.5)
            best = (area, w, h, ang, (cx_r, cy_r))

    assert best is not None
    area, w, h, ang, c_rot = best
    ca, sa = math.cos(ang), math.sin(ang)
    R_inv = np.array([[ca, -sa], [sa, ca]])
    c_world = R_inv @ np.asarray(c_rot)
    corners_local = [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]
    corners = [tuple(map(float, R_inv @ np.asarray(lp) + c_world)) for lp in corners_local]
    return {
        "valid": True,
        "center": (float(c_world[0]), float(c_world[1])),
        "width": w,
        "height": h,
        "angle_deg": float(math.degrees(ang)),
        "corners": corners,
        "area": area,
    }


def _fit_ellipse_lsq(pts: Sequence[Point2D]) -> dict:
    """基于归一化代数二次曲线 SVD + 中心二阶矩阵特征分解 (eigh) 的鲁棒椭圆拟合。"""
    arr = np.asarray(pts, dtype=float)
    c_mean = arr.mean(axis=0)
    scale = float(np.max(np.abs(arr - c_mean))) or 1.0
    u = (arr[:, 0] - c_mean[0]) / scale
    v = (arr[:, 1] - c_mean[1]) / scale
    D = np.column_stack([u * u, u * v, v * v, u, v, np.ones_like(u)])
    try:
        _, _, vt = np.linalg.svd(D, full_matrices=False)
    except np.linalg.LinAlgError:
        return {"valid": False}

    A, B, Cc, Dd, E, F = [float(x) for x in vt[-1]]
    if (A + Cc) < 0:
        A, B, Cc, Dd, E, F = -A, -B, -Cc, -Dd, -E, -F

    disc = 4.0 * A * Cc - B * B
    if disc <= 1e-8:
        return {"valid": False}

    cx_n = (B * E - 2.0 * Cc * Dd) / disc
    cy_n = (B * Dd - 2.0 * A * E) / disc
    f_center = A * cx_n * cx_n + B * cx_n * cy_n + Cc * cy_n * cy_n + Dd * cx_n + E * cy_n + F
    if -f_center <= 1e-10:
        return {"valid": False}

    Q = np.array([[A, B * 0.5], [B * 0.5, Cc]], dtype=float) / (-f_center)
    eigvals, eigvecs = np.linalg.eigh(Q)  # 升序：eigvals[0] <= eigvals[1]
    if eigvals[0] <= 1e-9 or eigvals[1] <= 1e-9:
        return {"valid": False}

    major = scale / math.sqrt(float(eigvals[0]))
    minor = scale / math.sqrt(float(eigvals[1]))
    major_vec = eigvecs[:, 0]
    theta = math.atan2(float(major_vec[1]), float(major_vec[0]))
    cx = cx_n * scale + float(c_mean[0])
    cy = cy_n * scale + float(c_mean[1])

    ca, sa = math.cos(theta), math.sin(theta)
    dx = arr[:, 0] - cx
    dy = arr[:, 1] - cy
    lu = dx * ca + dy * sa
    lv = -dx * sa + dy * ca
    rad_err = float(np.mean(np.abs(np.hypot(lu / max(major, 1e-6), lv / max(minor, 1e-6)) - 1.0)))
    return {
        "valid": True,
        "center": (cx, cy),
        "major": major,
        "minor": minor,
        "axis_ratio": major / max(minor, 1e-6),
        "angle_deg": float(math.degrees(theta)),
        "radial_err": rad_err,
    }


@dataclass
class RecognizedShape:
    kind: str                      # line / rect / triangle / circle / ellipse / free
    confidence: float
    params: dict = field(default_factory=dict)
    ideal_points: list[Point2D] = field(default_factory=list)
    closed: bool = False
    rms_error_mm: float = 0.0
    description: str = ""

    @property
    def kind_cn(self) -> str:
        return {
            "line": "标准直线",
            "rect": "标准矩形",
            "triangle": "标准三角形",
            "circle": "标准圆形",
            "ellipse": "标准椭圆",
            "free": "自由样条曲线",
        }.get(self.kind, self.kind)


def recognize_stroke(
    points: Sequence[Point2D],
    th: Optional[RecognitionThresholds] = None,
) -> Optional[RecognizedShape]:
    """对手绘点集执行多假设几何识别与规整。"""
    th = th or RecognitionThresholds()
    raw = dedupe_points(points, 0.05)
    if len(raw) < th.min_points:
        return None
    total_len = polyline_length(raw)
    if total_len < th.min_length_mm:
        return None

    uniform = resample_by_arclength(raw, 0.8)
    closed = len(uniform) >= 6 and math.hypot(
        uniform[0][0] - uniform[-1][0], uniform[0][1] - uniform[-1][1]
    ) <= max(4.5, total_len * 0.08)

    # 1. 直线判定
    line = _fit_line_svd(uniform)
    line_ratio = line["rms"] / max(total_len, 1e-6)
    if (not closed) and line_ratio < th.line_rms_ratio:
        ideal = [line["p0"], line["p1"]]
        conf = max(0.55, min(0.99, 1.0 - line_ratio / th.line_rms_ratio * 0.45))
        return RecognizedShape(
            kind="line",
            confidence=conf,
            params=line,
            ideal_points=ideal,
            closed=False,
            rms_error_mm=line["rms"],
            description=f"直线 | 长 {line['length']:.1f} mm, 倾角 {line['angle_deg']:.1f}°, 拟合RMS {line['rms']:.2f} mm",
        )

    # 2. 矩形判定（含周长比 + 4角命中 + 4边直线度三重防圆误判）
    rect = _min_area_bounding_rect(uniform)
    if closed and rect.get("valid"):
        poly_a = polygon_area(uniform)
        fill_ratio = poly_a / max(rect["area"], 1e-6)
        perim = 2.0 * (rect["width"] + rect["height"])
        perim_ratio = total_len / max(perim, 1e-6)
        corners = rect["corners"]
        diag = math.hypot(rect["width"], rect["height"])
        corner_tol = max(4.5, 0.11 * diag)
        corner_hits = sum(
            1 for c in corners if min(math.hypot(c[0] - p[0], c[1] - p[1]) for p in uniform) <= corner_tol
        )
        c_indices = sorted({int(np.argmin([math.hypot(c[0] - p[0], c[1] - p[1]) for p in uniform])) for c in corners})
        max_dev = 1.0
        if len(c_indices) == 4:
            devs = []
            for k in range(4):
                i0, i1 = c_indices[k], c_indices[(k + 1) % 4]
                seg = uniform[i0:i1 + 1] if i0 <= i1 else (uniform[i0:] + uniform[:i1 + 1])
                devs.append(chord_deviation_ratio(seg))
            max_dev = max(devs)

        if 0.78 <= fill_ratio <= 1.10 and 0.86 <= perim_ratio <= 1.22 and corner_hits >= 3 and max_dev <= 0.11:
            ideal = sample_rect(rect["center"], rect["width"], rect["height"], rect["angle_deg"])
            conf = max(0.60, min(0.98, 1.0 - max_dev * 3.0))
            return RecognizedShape(
                kind="rect",
                confidence=conf,
                params=rect,
                ideal_points=ideal,
                closed=True,
                rms_error_mm=max_dev * diag * 0.25,
                description=(
                    f"矩形 | 中心({rect['center'][0]:.1f},{rect['center'][1]:.1f}), "
                    f"{rect['width']:.1f}×{rect['height']:.1f} mm, 旋转 {rect['angle_deg']:.1f}°"
                ),
            )

    # 3. 三角形判定（闭合轮廓 RDP 简化恰好 3 个主顶点 + 3 条边近似直线）
    if closed:
        eps_tri = max(3.0, total_len * th.triangle_rdp_ratio)
        simp = rdp_simplify(uniform, eps=eps_tri)
        if len(simp) == 4 and math.hypot(simp[0][0] - simp[-1][0], simp[0][1] - simp[-1][1]) <= corner_tol if rect.get("valid") else 12.0:
            verts = simp[:3]
            v_idx = sorted({int(np.argmin([math.hypot(v[0] - p[0], v[1] - p[1]) for p in uniform])) for v in verts})
            if len(v_idx) == 3:
                devs = []
                for k in range(3):
                    i0, i1 = v_idx[k], v_idx[(k + 1) % 3]
                    seg = uniform[i0:i1 + 1] if i0 <= i1 else (uniform[i0:] + uniform[:i1 + 1])
                    devs.append(chord_deviation_ratio(seg))
                if max(devs) <= 0.10 and polygon_area(verts) > 50.0:
                    ideal = [*verts, verts[0]]
                    return RecognizedShape(
                        kind="triangle",
                        confidence=max(0.65, 1.0 - max(devs) * 3.0),
                        params={"vertices": verts},
                        ideal_points=ideal,
                        closed=True,
                        rms_error_mm=max(devs) * total_len / 3.0,
                        description=f"三角形 | 3 顶点闭合多边形, 边直线度偏差 {max(devs)*100:.1f}%",
                    )

    # 4. 标准圆判定
    circ = _fit_circle_gauss_newton(uniform)
    full_turn = circ["cover_deg"] >= 335.0
    if (closed or full_turn or circ["cover_deg"] >= th.circle_min_cover_deg) and circ["rms_ratio"] < th.circle_rms_ratio:
        if closed or full_turn or circ["closure"] <= th.circle_max_closure_ratio:
            ideal = sample_circle(circ["center"], circ["radius"], 160, circ["start_deg"], circ["ccw"])
            conf = max(0.55, min(0.99, 1.0 - circ["rms_ratio"] / th.circle_rms_ratio * 0.45))
            return RecognizedShape(
                kind="circle",
                confidence=conf,
                params=circ,
                ideal_points=ideal,
                closed=True,
                rms_error_mm=circ["rms"],
                description=(
                    f"标准圆 | 圆心({circ['center'][0]:.1f},{circ['center'][1]:.1f}), "
                    f"R={circ['radius']:.1f} mm, 残差 {circ['rms_ratio']*100:.1f}%"
                ),
            )

    # 5. 椭圆判定
    ell = _fit_ellipse_lsq(uniform)
    if closed and ell.get("valid") and ell["axis_ratio"] >= th.ellipse_min_axis_ratio and ell["radial_err"] < th.ellipse_max_radial_err:
        ideal = sample_ellipse(ell["center"], ell["major"], ell["minor"], ell["angle_deg"], 160)
        conf = max(0.55, min(0.96, 1.0 - ell["radial_err"] / th.ellipse_max_radial_err * 0.45))
        return RecognizedShape(
            kind="ellipse",
            confidence=conf,
            params=ell,
            ideal_points=ideal,
            closed=True,
            rms_error_mm=ell["radial_err"] * (ell["major"] + ell["minor"]) * 0.5,
            description=(
                f"椭圆 | 中心({ell['center'][0]:.1f},{ell['center'][1]:.1f}), "
                f"长短半轴 {ell['major']:.1f}/{ell['minor']:.1f} mm, 倾角 {ell['angle_deg']:.1f}°"
            ),
        )

    # 6. 自由曲线兜底（三次 B 样条平滑）
    bspline_pts = smooth_cubic_bspline(uniform, closed=closed, smooth_strength=28.0, total_samples=200)
    return RecognizedShape(
        kind="free",
        confidence=0.75,
        params={"point_count": len(bspline_pts)},
        ideal_points=bspline_pts,
        closed=closed,
        rms_error_mm=0.0,
        description=f"自由曲线 | 已应用三次 B 样条平滑 ({len(bspline_pts)} 采样点, 长 {polyline_length(bspline_pts):.1f} mm)",
    )


# ===========================================================================
# 运动规划数据结构与生成器（模式四 & 模式五共用）
# ===========================================================================
@dataclass
class MotionPlan:
    title: str
    segments: list[dict] = field(default_factory=list)
    preview_points: list[Point2D] = field(default_factory=list)
    cutting_length_mm: float = 0.0
    estimated_time_s: float = 0.0
    warnings: list[str] = field(default_factory=list)


def _clamp_with_fence(
    pts: Sequence[Point2D],
    travel_x: float,
    travel_y: float,
    fence: Optional[ElectronicFenceConfig],
) -> tuple[list[Point2D], list[str]]:
    lo_x = fence.min_x if (fence and fence.enabled) else 0.0
    hi_x = min(travel_x, fence.max_x if (fence and fence.enabled) else travel_x)
    lo_y = fence.min_y if (fence and fence.enabled) else 0.0
    hi_y = min(travel_y, fence.max_y if (fence and fence.enabled) else travel_y)
    warns: list[str] = []
    clamped: list[Point2D] = []
    out_of_bounds = False
    for x, y in pts:
        if x < lo_x or x > hi_x or y < lo_y or y > hi_y:
            out_of_bounds = True
        clamped.append((min(max(x, lo_x), hi_x), min(max(y, lo_y), hi_y)))
    if out_of_bounds:
        warns.append(f"部分点超出安全边界 [{lo_x:.0f},{hi_x:.0f}]×[{lo_y:.0f},{hi_y:.0f}] mm，已自动裁剪")
    return clamped, warns


def plan_from_recognized_shape(
    shape: RecognizedShape,
    speed_mm_s: float,
    override_points: Optional[Sequence[Point2D]] = None,
    travel_x: float = 200.0,
    travel_y: float = 200.0,
    fence: Optional[ElectronicFenceConfig] = None,
    is_scaled_or_transformed: bool = False,
) -> MotionPlan:
    """将识别/编辑后的几何图形转化为下位机插补指令序列。

    工程细节：下位机圆弧插补通过判断终点距离结束，整圆必须拆成两段 180° 圆弧。
    """
    pts = list(override_points if override_points is not None else shape.ideal_points)
    if len(pts) < 2:
        return MotionPlan(title=shape.kind_cn, warnings=["有效轨迹点不足"])

    pts, warns = _clamp_with_fence(pts, travel_x, travel_y, fence)
    rapid_spd = max(speed_mm_s, 40.0)

    # 标准圆且未做非等比畸变且未触边裁剪 -> 生成原生双半圆圆弧插补指令
    if shape.kind == "circle" and not is_scaled_or_transformed and not warns:
        cx, cy = shape.params["center"]
        r = float(shape.params["radius"])
        start_deg = float(shape.params.get("start_deg", 0.0))
        cw = not bool(shape.params.get("ccw", True))
        span = -360.0 if cw else 360.0
        sx = cx + r * math.cos(math.radians(start_deg))
        sy = cy + r * math.sin(math.radians(start_deg))
        segs = [
            {"type": "move", "x": sx, "y": sy, "speed": rapid_spd},
            {"type": "arc", "cx": cx, "cy": cy, "r": r, "a0": start_deg, "a1": start_deg + span * 0.5, "cw": cw, "speed": speed_mm_s},
            {"type": "arc", "cx": cx, "cy": cy, "r": r, "a0": start_deg + span * 0.5, "a1": start_deg + span, "cw": cw, "speed": speed_mm_s},
        ]
        circ_len = 2.0 * math.pi * r
        return MotionPlan(
            title=f"圆弧插补规划 ({shape.kind_cn})",
            segments=segs,
            preview_points=pts,
            cutting_length_mm=circ_len,
            estimated_time_s=circ_len / max(1.0, speed_mm_s) + 1.0,
            warnings=warns,
        )

    # 矩形 / 三角形 / 直线保留精确折线顶点；椭圆与自由样条按 ~1.5mm 弦长重采样防止碎片指令过多
    if shape.kind in ("ellipse", "free") and len(pts) > 12:
        raw_len = polyline_length(pts)
        pts = resample_by_arclength(pts, max(1.5, raw_len / 200.0))

    segs = [{"type": "move", "x": pts[0][0], "y": pts[0][1], "speed": rapid_spd}]
    cut_len = 0.0
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        if d < 1e-3:
            continue
        segs.append({"type": "line", "x0": x0, "y0": y0, "x1": x1, "y1": y1, "speed": speed_mm_s})
        cut_len += d

    return MotionPlan(
        title=f"直线插补规划 ({shape.kind_cn})",
        segments=segs,
        preview_points=pts,
        cutting_length_mm=cut_len,
        estimated_time_s=cut_len / max(1.0, speed_mm_s) + 0.8,
        warnings=warns,
    )


# ===========================================================================
# 模式五：参数化预设标准轨迹库与简易 G-Code 解析器
# ===========================================================================
PRESET_CATALOG = [
    "标准圆形 (双半圆圆弧插补)",
    "标准矩形框 (四段直线插补)",
    "正多边形 (可调边数)",
    "五角星图案 (交叉直线联动)",
    "阿基米德螺旋线 (连续曲率测试)",
    "利萨如八字曲线 (双轴谐波联动)",
    "蛇形光栅扫描路径 (工业涂胶/扫描)",
]

DEFAULT_DEMO_GCODE = """\
; 机电传动控制大作业 - 示例 G 代码程序 (方形外框 + 中心圆)
G00 X45.0 Y45.0 F50
G01 X155.0 Y45.0 F30
G01 X155.0 Y155.0 F30
G01 X45.0 Y155.0 F30
G01 X45.0 Y45.0 F30
G00 X135.0 Y100.0 F50
G03 X65.0 Y100.0 I-35.0 J0.0 F28
G03 X135.0 Y100.0 I35.0 J0.0 F28
G00 X100.0 Y100.0 F50
"""


def generate_preset_plan(
    preset_name: str,
    center_x: float = 100.0,
    center_y: float = 100.0,
    size_radius: float = 55.0,
    secondary_param: float = 6.0,
    rotate_deg: float = 0.0,
    speed_mm_s: float = 30.0,
    travel_x: float = 200.0,
    travel_y: float = 200.0,
    fence: Optional[ElectronicFenceConfig] = None,
) -> MotionPlan:
    """为『模式五：自动运行』生成参数化标准加工/测试轨迹规划。"""
    r = max(5.0, size_radius)
    rapid = max(speed_mm_s, 45.0)

    if preset_name.startswith("标准圆形"):
        pts = sample_circle((center_x, center_y), r, 160, rotate_deg, ccw=True)
        pts, warns = _clamp_with_fence(pts, travel_x, travel_y, fence)
        if not warns:
            sx = center_x + r * math.cos(math.radians(rotate_deg))
            sy = center_y + r * math.sin(math.radians(rotate_deg))
            segs = [
                {"type": "move", "x": sx, "y": sy, "speed": rapid},
                {"type": "arc", "cx": center_x, "cy": center_y, "r": r, "a0": rotate_deg, "a1": rotate_deg + 180.0, "cw": False, "speed": speed_mm_s},
                {"type": "arc", "cx": center_x, "cy": center_y, "r": r, "a0": rotate_deg + 180.0, "a1": rotate_deg + 360.0, "cw": False, "speed": speed_mm_s},
            ]
            length = 2.0 * math.pi * r
            return MotionPlan(preset_name, segs, pts, length, length / max(1.0, speed_mm_s) + 0.8, warns)
    elif preset_name.startswith("标准矩形"):
        w = r * 2.0
        h = max(10.0, r * 1.4)
        pts = sample_rect((center_x, center_y), w, h, rotate_deg)
    elif preset_name.startswith("正多边形"):
        sides = max(3, min(16, int(round(secondary_param))))
        pts = [
            (
                center_x + r * math.cos(math.radians(rotate_deg + 360.0 * i / sides)),
                center_y + r * math.sin(math.radians(rotate_deg + 360.0 * i / sides)),
            )
            for i in range(sides + 1)
        ]
    elif preset_name.startswith("五角星"):
        order = [0, 2, 4, 1, 3, 0]
        pts = [
            (
                center_x + r * math.cos(math.radians(90.0 + rotate_deg + 72.0 * idx)),
                center_y + r * math.sin(math.radians(90.0 + rotate_deg + 72.0 * idx)),
            )
            for idx in order
        ]
    elif preset_name.startswith("阿基米德螺旋线"):
        turns = max(1.5, min(6.0, secondary_param * 0.5))
        steps = int(turns * 48)
        pts = []
        for i in range(steps + 1):
            u = i / steps
            th = math.radians(rotate_deg) + u * turns * 2.0 * math.pi
            rr = 4.0 + (r - 4.0) * u
            pts.append((center_x + rr * math.cos(th), center_y + rr * math.sin(th)))
    elif preset_name.startswith("利萨如"):
        steps = 160
        raw_pts = [
            (
                center_x + r * math.sin(2.0 * math.pi * i / steps),
                center_y + r * 0.65 * math.sin(4.0 * math.pi * i / steps),
            )
            for i in range(steps + 1)
        ]
        pts = transform_points(raw_pts, rotate_deg=rotate_deg, pivot=(center_x, center_y))
    else:
        # 蛇形光栅扫描路径
        lines = max(3, min(15, int(round(secondary_param))))
        half_w = r
        half_h = r * 0.8
        raw_pts = []
        for i in range(lines):
            y = center_y - half_h + (2.0 * half_h) * (i / max(1, lines - 1))
            if i % 2 == 0:
                raw_pts.extend([(center_x - half_w, y), (center_x + half_w, y)])
            else:
                raw_pts.extend([(center_x + half_w, y), (center_x - half_w, y)])
        pts = transform_points(raw_pts, rotate_deg=rotate_deg, pivot=(center_x, center_y))

    pts, warns = _clamp_with_fence(pts, travel_x, travel_y, fence)
    segs = [{"type": "move", "x": pts[0][0], "y": pts[0][1], "speed": rapid}]
    length = 0.0
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        d = math.hypot(x1 - x0, y1 - y0)
        if d > 1e-3:
            segs.append({"type": "line", "x0": x0, "y0": y0, "x1": x1, "y1": y1, "speed": speed_mm_s})
            length += d
    return MotionPlan(preset_name, segs, pts, length, length / max(1.0, speed_mm_s) + 0.8, warns)


def parse_mini_gcode(
    script: str,
    default_speed: float = 30.0,
    travel_x: float = 200.0,
    travel_y: float = 200.0,
    fence: Optional[ElectronicFenceConfig] = None,
) -> MotionPlan:
    """解析简易数控 G 代码（支持 G0/G00 空走, G1/G01 直线插补, G2/G02 顺圆, G3/G03 逆圆, X/Y/I/J/F）。"""
    token_re = re.compile(r"([A-Za-z])\s*([-+]?\d+(?:\.\d+)?)")
    cur_x, cur_y = 0.0, 0.0
    feed = default_speed
    segments: list[dict] = []
    preview: list[Point2D] = []
    warnings: list[str] = []
    cut_len = 0.0

    for line_no, raw_line in enumerate(script.splitlines(), start=1):
        clean = raw_line.split(";")[0].split("(")[0].strip()
        if not clean:
            continue
        tokens = {m.group(1).upper(): float(m.group(2)) for m in token_re.finditer(clean)}
        if "G" not in tokens:
            continue
        g_code = int(round(tokens["G"]))
        if "F" in tokens:
            feed = max(1.0, min(120.0, tokens["F"]))
        tx = tokens.get("X", cur_x)
        ty = tokens.get("Y", cur_y)
        clamped_pts, w = _clamp_with_fence([(tx, ty)], travel_x, travel_y, fence)
        tx, ty = clamped_pts[0]
        if w and not warnings:
            warnings.extend(w)

        if g_code == 0:
            segments.append({"type": "move", "x": tx, "y": ty, "speed": max(feed, 40.0)})
            preview.append((tx, ty))
            cur_x, cur_y = tx, ty
        elif g_code == 1:
            d = math.hypot(tx - cur_x, ty - cur_y)
            if d > 1e-4:
                if not preview:
                    preview.append((cur_x, cur_y))
                segments.append({"type": "line", "x0": cur_x, "y0": cur_y, "x1": tx, "y1": ty, "speed": feed})
                preview.append((tx, ty))
                cut_len += d
            cur_x, cur_y = tx, ty
        elif g_code in (2, 3):
            cw = g_code == 2
            off_i = tokens.get("I", 0.0)
            off_j = tokens.get("J", 0.0)
            cx, cy = cur_x + off_i, cur_y + off_j
            r = math.hypot(cur_x - cx, cur_y - cy)
            if r < 0.5:
                warnings.append(f"第 {line_no} 行圆弧半径过小，已跳过")
                continue
            a0 = math.degrees(math.atan2(cur_y - cy, cur_x - cx))
            a1 = math.degrees(math.atan2(ty - cy, tx - cx))
            span = (a0 - a1) if cw else (a1 - a0)
            span %= 360.0
            if span < 1e-3:
                # 整圆拆两段 180°
                mid = a0 + (-180.0 if cw else 180.0)
                end = a0 + (-360.0 if cw else 360.0)
                segments.append({"type": "arc", "cx": cx, "cy": cy, "r": r, "a0": a0, "a1": mid, "cw": cw, "speed": feed})
                segments.append({"type": "arc", "cx": cx, "cy": cy, "r": r, "a0": mid, "a1": end, "cw": cw, "speed": feed})
                arc_pts = sample_circle((cx, cy), r, 96, a0, ccw=not cw)
                cut_len += 2.0 * math.pi * r
            else:
                target_a1 = a0 + (-span if cw else span)
                segments.append({"type": "arc", "cx": cx, "cy": cy, "r": r, "a0": a0, "a1": target_a1, "cw": cw, "speed": feed})
                arc_pts = sample_arc((cx, cy), r, a0, target_a1, cw, n=48)
                cut_len += math.radians(span) * r
            preview.extend(arc_pts)
            cur_x, cur_y = tx, ty
        else:
            warnings.append(f"第 {line_no} 行暂不支持 G{g_code:02d}")

    return MotionPlan(
        title="G-Code 自动加工程序",
        segments=segments,
        preview_points=preview,
        cutting_length_mm=cut_len,
        estimated_time_s=cut_len / max(1.0, feed) + 1.0,
        warnings=warnings,
    )
