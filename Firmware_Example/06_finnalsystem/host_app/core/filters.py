"""姿态信号滤波、自适应死区、非线性速度映射与 S 型加减速规划器。"""
from __future__ import annotations

import math
from typing import Sequence

from ..config import DEFAULT_TILT_SPEED_CURVE


def smoothstep01(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


class FirstOrderLowPass:
    """时间常数自适应一阶低通滤波器（抑制手部 5~12 Hz 生理抖动）。"""

    def __init__(self, cutoff_hz: float = 6.0) -> None:
        self.cutoff_hz = max(0.2, cutoff_hz)
        self._val: float | None = None

    def reset(self, init_val: float | None = None) -> None:
        self._val = init_val

    def update(self, x: float, dt: float) -> float:
        if self._val is None:
            self._val = x
            return x
        dt = max(1e-4, min(dt, 0.5))
        rc = 1.0 / (2.0 * math.pi * max(0.1, self.cutoff_hz))
        alpha = dt / (rc + dt)
        self._val += alpha * (x - self._val)
        return self._val

    @property
    def value(self) -> float:
        return 0.0 if self._val is None else self._val


class AdaptiveDeadzone:
    """带回滞（Hysteresis）的自适应死区：静止时死区略宽防误触，运动启动后平滑收缩保手感。"""

    def __init__(self, base_deg: float = 3.0, hysteresis_deg: float = 0.6) -> None:
        self.base_deg = max(0.5, base_deg)
        self.hysteresis_deg = max(0.0, hysteresis_deg)
        self._active = False

    def reset(self) -> None:
        self._active = False

    def apply(self, angle_deg: float) -> float:
        mag = abs(angle_deg)
        enter_th = self.base_deg + self.hysteresis_deg * 0.5
        exit_th = max(0.3, self.base_deg - self.hysteresis_deg * 0.5)
        if not self._active:
            if mag <= enter_th:
                return 0.0
            self._active = True
        else:
            if mag <= exit_th:
                self._active = False
                return 0.0
        eff = max(0.0, mag - exit_th)
        return math.copysign(eff, angle_deg)


def map_tilt_to_speed(
    abs_tilt_deg: float,
    curve: Sequence[tuple[float, float]] = DEFAULT_TILT_SPEED_CURVE,
    style: int = 1,
    speed_scale: float = 1.0,
) -> float:
    """将有效倾斜角（度）映射为目标线速度幅值（mm/s）。

    Args:
        abs_tilt_deg: 倾角绝对值（°）
        curve: 分段控制点 [(deg, speed_mm_s), ...]
        style: 0=分段线性, 1=Smoothstep S型柔和过渡, 2=二次精细增强曲线
        speed_scale: 全局速度倍率（如 0.2~1.5）
    """
    a = abs(abs_tilt_deg)
    if not curve:
        return 0.0
    if a <= curve[0][0]:
        return curve[0][1] * speed_scale
    for (a0, v0), (a1, v1) in zip(curve, curve[1:]):
        if a <= a1:
            span = a1 - a0
            if span < 1e-9:
                return v1 * speed_scale
            t = (a - a0) / span
            if style == 1:
                t = smoothstep01(t)
            elif style == 2:
                t = t * t
            return (v0 + (v1 - v0) * t) * speed_scale
    return curve[-1][1] * speed_scale


class SCurveScalarLimiter:
    """限制加速度（Accel）与加加速度（Jerk）的标量速度规划器。

    作用在合成速度模长上再按方向余弦分配至 Vx、Vy，保证斜向加速轨迹不发生折线畸变。
    """

    def __init__(self, max_accel: float = 400.0, max_jerk: float = 4000.0) -> None:
        self.max_accel = max(10.0, max_accel)
        self.max_jerk = max(50.0, max_jerk)
        self._v = 0.0
        self._a = 0.0

    def reset(self) -> None:
        self._v = 0.0
        self._a = 0.0

    def update(self, target_speed: float, dt: float) -> float:
        dt = max(1e-4, min(dt, 0.2))
        target_speed = max(0.0, target_speed)
        err = target_speed - self._v
        desired_a = max(-self.max_accel, min(self.max_accel, (err / max(dt, 1e-3)) * 0.4))
        max_da = self.max_jerk * dt
        self._a += max(-max_da, min(max_da, desired_a - self._a))
        self._a = max(-self.max_accel, min(self.max_accel, self._a))
        next_v = self._v + self._a * dt
        if (err >= 0 and next_v > target_speed) or (err < 0 and next_v < target_speed):
            next_v = target_speed
            self._a = 0.0
        self._v = max(0.0, next_v)
        return self._v
