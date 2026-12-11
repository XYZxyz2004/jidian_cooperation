"""智能手势识别状态机（对应《方案.txt》2.4 节手势动作表）。

支持跨模式快捷手势（带防误触冷却时间与启用开关）：
1. 快速左右摇晃（SHAKE_STOP）：暂停/急停当前运动（最高优先级安全手势）；
2. 顺时针快速旋转（ROTATE_CW）：切换至下一工作模式；
3. 逆时针快速旋转（ROTATE_CCW）：快捷切入『模式二：精密控制』；
4. 保持水平静置 2 秒（LEVEL_HOLD_CAL）：自动重新校准姿态相对零点（默认需勾选启用，防止操作停顿时误归零）。
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import Optional

from ..protocol.bwt901cl import ImuSample


class GestureType(str, Enum):
    SHAKE_STOP = "快速摇晃 -> 紧急暂停"
    ROTATE_CW = "顺时针旋转 -> 切换下一模式"
    ROTATE_CCW = "逆时针旋转 -> 精密微调模式"
    LEVEL_HOLD_CAL = "水平静置2秒 -> 零点重校准"


@dataclass
class GestureEvent:
    gesture: GestureType
    timestamp: float
    detail: str


class GestureRecognizer:
    """基于滑动时间窗角速度/加速度特征与状态机的轻量实时手势识别器。"""

    def __init__(self) -> None:
        self.enabled: bool = True
        self.allow_mode_switch_gesture: bool = True
        self.allow_auto_level_zero: bool = False

        self._gx_window: deque[tuple[float, float]] = deque(maxlen=80)  # (t, gx)
        self._cw_hold_s: float = 0.0
        self._ccw_hold_s: float = 0.0
        self._level_hold_s: float = 0.0
        self._cooldown_until: float = 0.0
        self._last_t: Optional[float] = None

    def reset(self) -> None:
        self._gx_window.clear()
        self._cw_hold_s = 0.0
        self._ccw_hold_s = 0.0
        self._level_hold_s = 0.0
        self._last_t = None

    def update(self, sample: ImuSample) -> Optional[GestureEvent]:
        if not self.enabled:
            return None
        t = sample.t
        dt = 0.01 if self._last_t is None else max(0.0, min(0.2, t - self._last_t))
        self._last_t = t

        self._gx_window.append((t, sample.gx))
        while self._gx_window and (t - self._gx_window[0][0]) > 0.65:
            self._gx_window.popleft()

        if t < self._cooldown_until:
            return None

        # 1. 快速左右摇动检测：0.65s 窗口内 |gx| 峰值 > 210°/s 且高幅正负翻转 >= 2 次
        high_peaks = [1 if gx > 180.0 else (-1 if gx < -180.0 else 0) for _, gx in self._gx_window]
        non_zero = [p for p in high_peaks if p != 0]
        flips = sum(1 for a, b in zip(non_zero, non_zero[1:]) if a != b)
        if flips >= 2 or abs(sample.ax) > 1.85:
            self._cooldown_until = t + 1.2
            self._gx_window.clear()
            return GestureEvent(
                gesture=GestureType.SHAKE_STOP,
                timestamp=t,
                detail=f"检测到快速摇晃 (角速度翻转 {flips} 次, |Ax|={abs(sample.ax):.2f}g)",
            )

        # 2. 顺/逆时针绕 Z 轴旋转手势（要求近似水平握持 |Roll|,|Pitch| < 16°，避免倾斜绘图时误触发）
        if self.allow_mode_switch_gesture and abs(sample.roll) < 16.0 and abs(sample.pitch) < 16.0:
            if sample.gz < -155.0:
                self._cw_hold_s += dt
                self._ccw_hold_s = 0.0
                if self._cw_hold_s >= 0.14:
                    self._cw_hold_s = 0.0
                    self._cooldown_until = t + 1.5
                    return GestureEvent(
                        gesture=GestureType.ROTATE_CW,
                        timestamp=t,
                        detail=f"检测到顺时针手腕旋转 (Gz={sample.gz:.0f}°/s)",
                    )
            elif sample.gz > 155.0:
                self._ccw_hold_s += dt
                self._cw_hold_s = 0.0
                if self._ccw_hold_s >= 0.14:
                    self._ccw_hold_s = 0.0
                    self._cooldown_until = t + 1.5
                    return GestureEvent(
                        gesture=GestureType.ROTATE_CCW,
                        timestamp=t,
                        detail=f"检测到逆时针手腕旋转 (Gz={sample.gz:.0f}°/s)",
                    )
            else:
                self._cw_hold_s = max(0.0, self._cw_hold_s - dt * 2.0)
                self._ccw_hold_s = max(0.0, self._ccw_hold_s - dt * 2.0)

        # 3. 保持水平静置 2 秒自动重校准相对零位
        if self.allow_auto_level_zero:
            still = (
                abs(sample.gx) < 3.5
                and abs(sample.gy) < 3.5
                and abs(sample.gz) < 3.5
                and abs(sample.raw_roll) < 5.0
                and abs(sample.raw_pitch) < 5.0
            )
            if still:
                self._level_hold_s += dt
                if self._level_hold_s >= 2.0:
                    self._level_hold_s = 0.0
                    self._cooldown_until = t + 4.0
                    return GestureEvent(
                        gesture=GestureType.LEVEL_HOLD_CAL,
                        timestamp=t,
                        detail="传感器水平静止满 2.0 秒，已自动刷新相对零点",
                    )
            else:
                self._level_hold_s = 0.0

        return None
