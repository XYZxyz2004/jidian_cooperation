"""五种核心工作模式控制器与统一状态机调度引擎（重点实现《方案.txt》第五节全部五种模式）。

五种模式清单：
1. SomatosensoryModeController （模式一：体感控制）
2. PrecisionModeController     （模式二：精密控制）
3. TeachPlaybackModeController （模式三：示教再现）
4. SmartDrawingModeController  （模式四：智能绘图）
5. AutoPresetModeController    （模式五：自动运行）
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Optional, Sequence

import numpy as np

from ..config import DEFAULT_TILT_SPEED_CURVE, StageMechanicalConfig, WorkMode
from ..hal.stage_interface import LowerComputerInterface, StageStateCode
from ..protocol.bwt901cl import ImuSample
from .filters import AdaptiveDeadzone, FirstOrderLowPass, SCurveScalarLimiter, map_tilt_to_speed
from .geometry import (
    DEFAULT_DEMO_GCODE,
    MotionPlan,
    Point2D,
    PRESET_CATALOG,
    RecognizedShape,
    generate_preset_plan,
    moving_average_smooth,
    parse_mini_gcode,
    plan_from_recognized_shape,
    polyline_length,
    recognize_stroke,
    smooth_cubic_bspline,
    transform_points,
)
from .storage import TeachSamplePoint


# ===========================================================================
# 公共执行器：握手式分段插补调度器（模式四、模式五共用）
# ===========================================================================
class SegmentPlanExecutor:
    """将 MotionPlan 中的 move / line / arc 段按『下发 -> 等待 IDLE 稳定 -> 下一段』握手执行。"""

    def __init__(
        self,
        stage: LowerComputerInterface,
        on_log: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.stage = stage
        self.on_log = on_log or (lambda _: None)
        self.plan: Optional[MotionPlan] = None
        self.seg_index: int = -1
        self.running: bool = False
        self.paused: bool = False
        self.single_step_mode: bool = False
        self.loop_target: int = 1        # 0 表示无限循环
        self.loops_completed: int = 0
        self._idle_stable_s: float = 0.0
        self._seg_elapsed_s: float = 0.0
        self._saw_busy: bool = False

    @property
    def total_segments(self) -> int:
        return len(self.plan.segments) if self.plan else 0

    @property
    def progress_ratio(self) -> float:
        tot = self.total_segments
        if tot <= 0:
            return 0.0
        return max(0.0, min(1.0, (self.seg_index + 1) / tot))

    def load_and_start(
        self,
        plan: MotionPlan,
        loop_count: int = 1,
        single_step: bool = False,
    ) -> bool:
        if not plan.segments:
            self.on_log("规划运动段为空，无法启动执行")
            return False
        self.plan = plan
        self.seg_index = -1
        self.loop_target = max(0, loop_count)
        self.loops_completed = 0
        self.single_step_mode = single_step
        self.running = True
        self.paused = False
        self._dispatch_next()
        return True

    def step_once(self, plan: Optional[MotionPlan] = None) -> bool:
        if not self.running:
            if plan is None or not plan.segments:
                return False
            return self.load_and_start(plan, loop_count=1, single_step=True)
        if self.paused:
            self.paused = False
            self.single_step_mode = True
            self._dispatch_next()
            return True
        return False

    def pause(self) -> None:
        if self.running and not self.paused:
            self.paused = True
            self.stage.emergency_stop()
            self.on_log("已暂停自动插补任务")

    def resume(self) -> None:
        if self.running and self.paused:
            self.paused = False
            self.single_step_mode = False
            # 重新下发当前未完成段
            self.seg_index = max(-1, self.seg_index - 1)
            self._dispatch_next()
            self.on_log("已继续自动插补任务")

    def stop(self) -> None:
        if self.running:
            self.running = False
            self.paused = False
            self.stage.emergency_stop()

    def tick(self, dt: float) -> None:
        if not self.running or self.paused or self.plan is None:
            return
        self._seg_elapsed_s += dt
        st = self.stage.telemetry.state
        if st in (StageStateCode.INTERPOLATING, StageStateCode.MOVING_DIRECT, StageStateCode.HOMING):
            self._saw_busy = True
            self._idle_stable_s = 0.0
        elif st in (StageStateCode.IDLE, StageStateCode.FENCE_BLOCKED):
            self._idle_stable_s += dt
            if self._idle_stable_s >= 0.04 or (not self._saw_busy and self._seg_elapsed_s >= 0.15):
                if self.single_step_mode:
                    self.paused = True
                    self.on_log(f"单步完成：第 {self.seg_index + 1}/{self.total_segments} 段到位")
                    return
                self._dispatch_next()

        if self._seg_elapsed_s > 30.0:
            self.on_log(f"警告：第 {self.seg_index + 1} 段执行超时，自动跳至下一段")
            self._dispatch_next()

    def _dispatch_next(self) -> None:
        if self.plan is None:
            self.running = False
            return
        self.seg_index += 1
        if self.seg_index >= len(self.plan.segments):
            self.loops_completed += 1
            if self.loop_target == 0 or self.loops_completed < self.loop_target:
                self.on_log(f"已完成第 {self.loops_completed} 轮轨迹，开始下一循环…")
                self.seg_index = 0
            else:
                self.running = False
                self.paused = False
                self.on_log(f"自动轨迹执行完毕（共 {self.loops_completed} 轮，{len(self.plan.segments)} 段指令）")
                return

        seg = self.plan.segments[self.seg_index]
        self._seg_elapsed_s = 0.0
        self._idle_stable_s = 0.0
        self._saw_busy = False
        kind = seg.get("type")
        if kind == "move":
            self.stage.move_abs(seg["x"], seg["y"], seg.get("speed", 45.0))
        elif kind == "line":
            self.stage.line_interp(seg["x0"], seg["y0"], seg["x1"], seg["y1"], seg.get("speed", 30.0))
        elif kind == "arc":
            self.stage.arc_interp(
                seg["cx"],
                seg["cy"],
                seg["r"],
                seg["a0"],
                seg["a1"],
                bool(seg.get("cw", False)),
                seg.get("speed", 28.0),
            )


# ===========================================================================
# 模式一：体感控制（Somatosensory Control & Stepless Speed）
# ===========================================================================
@dataclass
class SomatosensoryOutput:
    enabled: bool = False
    filtered_roll: float = 0.0
    filtered_pitch: float = 0.0
    vx_mm_s: float = 0.0
    vy_mm_s: float = 0.0
    speed_mm_s: float = 0.0
    speed_zone: str = "静止死区"


class SomatosensoryModeController:
    """模式一：手持姿态角控制工作台二维运动方向与无级调速。"""

    def __init__(self, stage: LowerComputerInterface, mech: StageMechanicalConfig) -> None:
        self.stage = stage
        self.mech = mech
        self.active: bool = False
        self.curve_style: int = 1            # 0=分段线性, 1=Smoothstep, 2=指数精细
        self.speed_gain: float = 1.0         # 0.2 ~ 1.5 倍率
        self.invert_x: bool = False
        self.invert_y: bool = False

        self.lpf_x = FirstOrderLowPass(6.0)
        self.lpf_y = FirstOrderLowPass(6.0)
        self.dz_x = AdaptiveDeadzone(3.0, 0.5)
        self.dz_y = AdaptiveDeadzone(3.0, 0.5)
        self.s_limiter = SCurveScalarLimiter(mech.max_accel_mm_s2, mech.max_jerk_mm_s3)
        self.trail: list[Point2D] = []
        self.last_output = SomatosensoryOutput()

    def set_params(self, deadzone_deg: float, lpf_hz: float, speed_gain: float, curve_style: int) -> None:
        self.dz_x.base_deg = max(0.5, deadzone_deg)
        self.dz_y.base_deg = max(0.5, deadzone_deg)
        self.lpf_x.cutoff_hz = max(0.5, lpf_hz)
        self.lpf_y.cutoff_hz = max(0.5, lpf_hz)
        self.speed_gain = max(0.1, min(2.0, speed_gain))
        self.curve_style = curve_style

    def start(self) -> None:
        self.active = True
        self.s_limiter.reset()

    def stop(self) -> None:
        self.active = False
        self.s_limiter.reset()
        self.stage.set_velocity(0.0, 0.0)
        self.last_output = SomatosensoryOutput(enabled=False)

    def clear_trail(self) -> None:
        self.trail.clear()

    def update(self, sample: ImuSample, dt: float) -> SomatosensoryOutput:
        raw_rx = -sample.roll if self.invert_x else sample.roll
        raw_py = -sample.pitch if self.invert_y else sample.pitch
        fx = self.lpf_x.update(raw_rx, dt)
        fy = self.lpf_y.update(raw_py, dt)

        if not self.active:
            self.last_output = SomatosensoryOutput(False, fx, fy, 0.0, 0.0, 0.0, "待机锁定")
            return self.last_output

        ex = self.dz_x.apply(fx)
        ey = self.dz_y.apply(fy)

        # 用倾角向量模长查表以实现各向同性二维无级调速
        tilt_mag = math.hypot(fx, fy)
        eff_mag = math.hypot(ex, ey)
        if eff_mag < 1e-6:
            raw_target_spd = 0.0
            ux, uy = 0.0, 0.0
        else:
            raw_target_spd = map_tilt_to_speed(
                tilt_mag,
                DEFAULT_TILT_SPEED_CURVE,
                style=self.curve_style,
                speed_scale=self.speed_gain,
            )
            raw_target_spd = min(raw_target_spd, self.mech.max_speed_mm_s)
            ux, uy = ex / eff_mag, ey / eff_mag

        smooth_spd = self.s_limiter.update(raw_target_spd, dt)
        vx, vy = ux * smooth_spd, uy * smooth_spd
        self.stage.set_velocity(vx, vy)

        tx, ty = self.stage.telemetry.x_mm, self.stage.telemetry.y_mm
        if not self.trail or math.hypot(tx - self.trail[-1][0], ty - self.trail[-1][1]) >= 0.3:
            self.trail.append((tx, ty))
            if len(self.trail) > 4000:
                del self.trail[:1000]

        if tilt_mag < self.dz_x.base_deg:
            zone = "静止死区 (0~3°)"
        elif tilt_mag < 10.0:
            zone = "低速精细区 (3~10°)"
        elif tilt_mag < 20.0:
            zone = "中速巡航区 (10~20°)"
        elif tilt_mag < 30.0:
            zone = "高速运动区 (20~30°)"
        else:
            zone = "最大速度限幅 (>30°)"

        self.last_output = SomatosensoryOutput(True, fx, fy, vx, vy, smooth_spd, zone)
        return self.last_output


# ===========================================================================
# 模式二：精密控制（Precision Micro-Positioning & Step Jogging）
# ===========================================================================
class PrecisionSubMode(str, Enum):
    PULSE_STEP = "姿态脉冲定步长点动"
    FINE_CREEP = "微速比例蠕动微调"


class AxisLockMode(str, Enum):
    DOMINANT = "主轴防串扰锁定 (推荐)"
    FREE_2D = "XY 双轴自由微调"
    LOCK_X = "仅允许 X 轴运动"
    LOCK_Y = "仅允许 Y 轴运动"


class PrecisionModeController:
    """模式二：小范围、低速、亚毫米级高精度定位与姿态脉冲点动控制。"""

    def __init__(self, stage: LowerComputerInterface, mech: StageMechanicalConfig) -> None:
        self.stage = stage
        self.mech = mech
        self.active: bool = False
        self.sub_mode: PrecisionSubMode = PrecisionSubMode.PULSE_STEP
        self.axis_lock: AxisLockMode = AxisLockMode.DOMINANT
        self.step_size_mm: float = 0.5          # 单次脉冲步距 (0.05 ~ 5.0 mm)
        self.fine_max_speed_mm_s: float = 3.0   # 蠕动最大速度 (0.5 ~ 8.0 mm/s)
        self.grid_snap_mm: float = 0.0          # 0=关闭栅格吸附, >0 按步距对齐
        self.trigger_deg: float = 10.0          # 姿态脉冲触发阈值
        self.release_deg: float = 5.0           # 回中解锁阈值

        self.work_origin: Point2D = (0.0, 0.0)  # 局部工件坐标系原点 (类似 G54)
        self.step_count: int = 0
        self._pulse_armed_x: bool = True
        self._pulse_armed_y: bool = True
        self._hold_repeat_x: float = 0.0
        self._hold_repeat_y: float = 0.0
        self.lpf_x = FirstOrderLowPass(2.5)     # 强阻尼低通滤除一切细微手震
        self.lpf_y = FirstOrderLowPass(2.5)
        self.trail: list[Point2D] = []

    def set_local_zero(self) -> Point2D:
        self.work_origin = (self.stage.telemetry.x_mm, self.stage.telemetry.y_mm)
        return self.work_origin

    @property
    def local_coords(self) -> Point2D:
        return (
            self.stage.telemetry.x_mm - self.work_origin[0],
            self.stage.telemetry.y_mm - self.work_origin[1],
        )

    def return_to_local_zero(self) -> None:
        self.stage.move_abs(self.work_origin[0], self.work_origin[1], max(5.0, self.fine_max_speed_mm_s * 3.0))

    def manual_jog(self, axis: str, direction: int) -> None:
        """界面点动按钮 / 键盘方向键微步进。"""
        delta = self.step_size_mm * (1 if direction >= 0 else -1)
        dx = delta if axis.upper() == "X" else 0.0
        dy = delta if axis.upper() == "Y" else 0.0
        tx = self.stage.telemetry.x_mm + dx
        ty = self.stage.telemetry.y_mm + dy
        if self.grid_snap_mm > 1e-4:
            tx = round(tx / self.grid_snap_mm) * self.grid_snap_mm
            ty = round(ty / self.grid_snap_mm) * self.grid_snap_mm
        spd = max(2.0, min(15.0, self.step_size_mm * 12.0))
        self.stage.move_abs(tx, ty, spd)
        self.step_count += 1
        self._record_point(tx, ty)

    def start(self) -> None:
        self.active = True
        self._pulse_armed_x = True
        self._pulse_armed_y = True

    def stop(self) -> None:
        self.active = False
        self.stage.set_velocity(0.0, 0.0)

    def _apply_axis_lock(self, rx: float, py: float) -> tuple[float, float]:
        if self.axis_lock == AxisLockMode.LOCK_X:
            return rx, 0.0
        if self.axis_lock == AxisLockMode.LOCK_Y:
            return 0.0, py
        if self.axis_lock == AxisLockMode.DOMINANT:
            if abs(rx) >= abs(py) * 1.15:
                return rx, 0.0
            if abs(py) > abs(rx) * 1.15:
                return 0.0, py
            # 接近 45° 对角线时选绝对值更大轴，杜绝微调时另一轴漂移
            return (rx, 0.0) if abs(rx) >= abs(py) else (0.0, py)
        return rx, py

    def _record_point(self, x: float, y: float) -> None:
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= 0.04:
            self.trail.append((x, y))
            if len(self.trail) > 3000:
                del self.trail[:800]

    def update(self, sample: ImuSample, dt: float) -> tuple[float, float]:
        fx = self.lpf_x.update(sample.roll, dt)
        fy = self.lpf_y.update(sample.pitch, dt)
        if not self.active:
            return fx, fy

        ax_roll, ay_pitch = self._apply_axis_lock(fx, fy)

        if self.sub_mode == PrecisionSubMode.FINE_CREEP:
            dz = 3.5
            vx = 0.0 if abs(ax_roll) <= dz else math.copysign(
                min(self.fine_max_speed_mm_s, ((abs(ax_roll) - dz) / 22.0) * self.fine_max_speed_mm_s),
                ax_roll,
            )
            vy = 0.0 if abs(ay_pitch) <= dz else math.copysign(
                min(self.fine_max_speed_mm_s, ((abs(ay_pitch) - dz) / 22.0) * self.fine_max_speed_mm_s),
                ay_pitch,
            )
            self.stage.set_velocity(vx, vy)
            self._record_point(self.stage.telemetry.x_mm, self.stage.telemetry.y_mm)
            return fx, fy

        # 姿态脉冲定步长点动：倾斜超阈值触发一拍固定步长，回中后才允许下一拍（长按满 0.65s 低频连发）
        if abs(fx) <= self.release_deg:
            self._pulse_armed_x = True
            self._hold_repeat_x = 0.0
        elif abs(ax_roll) >= self.trigger_deg:
            if self._pulse_armed_x:
                self._pulse_armed_x = False
                self._hold_repeat_x = 0.0
                self.manual_jog("X", 1 if ax_roll > 0 else -1)
            else:
                self._hold_repeat_x += dt
                if self._hold_repeat_x >= 0.65:
                    self._hold_repeat_x = 0.0
                    self.manual_jog("X", 1 if ax_roll > 0 else -1)

        if abs(fy) <= self.release_deg:
            self._pulse_armed_y = True
            self._hold_repeat_y = 0.0
        elif abs(ay_pitch) >= self.trigger_deg:
            if self._pulse_armed_y:
                self._pulse_armed_y = False
                self._hold_repeat_y = 0.0
                self.manual_jog("Y", 1 if ay_pitch > 0 else -1)
            else:
                self._hold_repeat_y += dt
                if self._hold_repeat_y >= 0.65:
                    self._hold_repeat_y = 0.0
                    self.manual_jog("Y", 1 if ay_pitch > 0 else -1)

        return fx, fy


# ===========================================================================
# 模式三：示教再现（Teach & Playback System）
# ===========================================================================
class TeachState(str, Enum):
    IDLE = "待机"
    RECORDING = "示教录制中"
    REC_PAUSED = "录制已暂停"
    PLAYING = "轨迹再现中"
    PLAY_PAUSED = "回放已暂停"


@dataclass
class TrackingErrorReport:
    sample_count: int = 0
    rmse_mm: float = 0.0
    max_error_mm: float = 0.0
    mean_error_mm: float = 0.0


class TeachPlaybackModeController:
    """模式三：人工体感示教录制、轨迹滤波/裁剪编辑、多倍速正反向循环复现与跟踪误差分析。"""

    def __init__(
        self,
        stage: LowerComputerInterface,
        soma_helper: SomatosensoryModeController,
        on_log: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.stage = stage
        self.soma = soma_helper
        self.on_log = on_log or (lambda _: None)

        self.state: TeachState = TeachState.IDLE
        self.recorded_points: list[TeachSamplePoint] = []
        self.playback_trace: list[Point2D] = []
        self.speed_factor: float = 1.0      # 0.5x / 1.0x / 2.0x 等
        self.reverse_play: bool = False
        self.loop_play: bool = False

        self._rec_elapsed_s: float = 0.0
        self._play_cursor_s: float = 0.0
        self._play_seq: list[TeachSamplePoint] = []
        self._errors_sq: list[float] = []
        self._errors_abs: list[float] = []
        self.error_report = TrackingErrorReport()

    @property
    def duration_s(self) -> float:
        return self.recorded_points[-1].t if self.recorded_points else 0.0

    @property
    def reference_xy(self) -> list[Point2D]:
        return [(p.x, p.y) for p in self.recorded_points]

    def start_recording(self) -> None:
        self.stop_all()
        self.recorded_points.clear()
        self.playback_trace.clear()
        self._rec_elapsed_s = 0.0
        self.soma.start()
        self.state = TeachState.RECORDING
        self.on_log("模式三：开始示教录制——倾斜传感器移动工作台，运动轨迹将被实时采样")

    def pause_recording(self) -> None:
        if self.state == TeachState.RECORDING:
            self.state = TeachState.REC_PAUSED
            self.soma.stop()
            self.on_log("示教录制已暂停")
        elif self.state == TeachState.REC_PAUSED:
            self.state = TeachState.RECORDING
            self.soma.start()
            self.on_log("继续示教录制")

    def finish_recording(self) -> None:
        if self.state in (TeachState.RECORDING, TeachState.REC_PAUSED):
            self.soma.stop()
            self.state = TeachState.IDLE
            self.on_log(
                f"示教录制完成：共 {len(self.recorded_points)} 点，时长 {self.duration_s:.2f} s，"
                f"路径长 {polyline_length(self.reference_xy):.1f} mm"
            )

    def load_points(self, points: Sequence[TeachSamplePoint]) -> None:
        self.stop_all()
        self.recorded_points = list(points)
        if self.recorded_points:
            t0 = self.recorded_points[0].t
            for p in self.recorded_points:
                p.t -= t0
        self.playback_trace.clear()
        self.error_report = TrackingErrorReport()

    def smooth_recorded_trajectory(self, window: int = 7) -> int:
        """对示教轨迹做零相位滑动平均滤波优化（消除人工手抖毛刺）。"""
        if len(self.recorded_points) < 5:
            return 0
        xy = [(p.x, p.y) for p in self.recorded_points]
        sm = moving_average_smooth(xy, window=window, closed=False)
        for p, (nx, ny) in zip(self.recorded_points, sm):
            p.x, p.y = nx, ny
        for a, b in zip(self.recorded_points, self.recorded_points[1:]):
            dt = max(1e-3, b.t - a.t)
            a.vx = (b.x - a.x) / dt
            a.vy = (b.y - a.y) / dt
        self.recorded_points[-1].vx = self.recorded_points[-1].vy = 0.0
        return len(self.recorded_points)

    def trim_trajectory_range(self, start_pct: float, end_pct: float) -> int:
        """局部编辑：按百分比区间裁剪轨迹（或切除首尾多余等待段）。"""
        n = len(self.recorded_points)
        if n < 4:
            return n
        i0 = max(0, min(n - 2, int(round(n * max(0.0, min(0.95, start_pct / 100.0))))))
        i1 = max(i0 + 2, min(n, int(round(n * max(0.05, min(1.0, end_pct / 100.0))))))
        sub = self.recorded_points[i0:i1]
        t0 = sub[0].t
        for p in sub:
            p.t -= t0
        self.recorded_points = sub
        return len(self.recorded_points)

    def start_playback(self, speed_factor: float = 1.0, reverse: bool = False, loop: bool = False) -> bool:
        if len(self.recorded_points) < 2:
            self.on_log("当前没有可回放的示教轨迹，请先录制或从数据库加载")
            return False
        self.soma.stop()
        self.speed_factor = max(0.2, min(4.0, speed_factor))
        self.reverse_play = reverse
        self.loop_play = loop

        if reverse:
            t_end = self.recorded_points[-1].t
            self._play_seq = [
                TeachSamplePoint(
                    t=t_end - p.t,
                    x=p.x,
                    y=p.y,
                    vx=-p.vx,
                    vy=-p.vy,
                    roll=p.roll,
                    pitch=p.pitch,
                    pen_down=p.pen_down,
                )
                for p in reversed(self.recorded_points)
            ]
        else:
            self._play_seq = list(self.recorded_points)

        self._play_cursor_s = 0.0
        self.playback_trace.clear()
        self._errors_sq.clear()
        self._errors_abs.clear()
        self.error_report = TrackingErrorReport()

        # 先将工作台移至回放起点
        first = self._play_seq[0]
        self.stage.move_abs(first.x, first.y, 45.0)
        self.state = TeachState.PLAYING
        self.on_log(
            f"开始示教再现：倍率 {self.speed_factor:.2f}x | {'反向' if reverse else '正向'} | "
            f"{'循环' if loop else '单次'}"
        )
        return True

    def toggle_pause_playback(self) -> None:
        if self.state == TeachState.PLAYING:
            self.state = TeachState.PLAY_PAUSED
            self.stage.set_velocity(0.0, 0.0)
            self.on_log("示教回放已暂停")
        elif self.state == TeachState.PLAY_PAUSED:
            self.state = TeachState.PLAYING
            self.on_log("继续示教回放")

    def stop_all(self) -> None:
        self.soma.stop()
        self.stage.emergency_stop()
        self.state = TeachState.IDLE

    def update(self, sample: Optional[ImuSample], dt: float) -> None:
        if self.state == TeachState.RECORDING:
            if sample is not None:
                out = self.soma.update(sample, dt)
                self._rec_elapsed_s += dt
                tx, ty = self.stage.telemetry.x_mm, self.stage.telemetry.y_mm
                if (
                    not self.recorded_points
                    or (self._rec_elapsed_s - self.recorded_points[-1].t) >= 0.025
                ):
                    self.recorded_points.append(
                        TeachSamplePoint(
                            t=self._rec_elapsed_s,
                            x=tx,
                            y=ty,
                            vx=out.vx_mm_s,
                            vy=out.vy_mm_s,
                            roll=out.filtered_roll,
                            pitch=out.filtered_pitch,
                            pen_down=out.speed_mm_s > 0.3,
                        )
                    )
            return

        if self.state == TeachState.PLAYING and len(self._play_seq) >= 2:
            total_t = max(1e-3, self._play_seq[-1].t)
            # 若工作台刚启动还在快速移向起点且游标为 0，等接近起点再推进回放时间轴
            p_start = self._play_seq[0]
            if self._play_cursor_s == 0.0 and math.hypot(
                self.stage.telemetry.x_mm - p_start.x, self.stage.telemetry.y_mm - p_start.y
            ) > 1.5:
                return

            # 动态速度饱和时间缩放（CNC 倍率限速保护）：防止 2x 倍速超出机械最大速度导致轮廓滞后失真
            _, _, pre_vx, pre_vy = self._interp_ref(self._play_cursor_s)
            ref_spd = math.hypot(pre_vx, pre_vy)
            v_budget = self.stage.mech.max_speed_mm_s * 0.92
            eff_factor = self.speed_factor
            if ref_spd * eff_factor > v_budget and ref_spd > 1e-3:
                eff_factor = v_budget / ref_spd

            self._play_cursor_s += dt * eff_factor
            if self._play_cursor_s >= total_t:
                end_pt = self._play_seq[-1]
                self.stage.move_abs(end_pt.x, end_pt.y, 25.0)
                self._record_tracking_error(end_pt.x, end_pt.y)
                if self.loop_play:
                    self._play_cursor_s = 0.0
                    self.playback_trace.clear()
                    self.stage.move_abs(self._play_seq[0].x, self._play_seq[0].y, 45.0)
                else:
                    self.state = TeachState.IDLE
                    self.on_log(
                        f"示教再现完成！轨迹复现 RMSE={self.error_report.rmse_mm:.3f} mm, "
                        f"最大偏差={self.error_report.max_error_mm:.3f} mm"
                    )
                return

            # 线性插值当前时刻期望参考位置与前馈速度 + P 位置闭环引导
            ref_x, ref_y, ff_vx, ff_vy = self._interp_ref(self._play_cursor_s)
            cur_x, cur_y = self.stage.telemetry.x_mm, self.stage.telemetry.y_mm
            kp = 14.0
            cmd_vx = ff_vx * eff_factor + kp * (ref_x - cur_x)
            cmd_vy = ff_vy * eff_factor + kp * (ref_y - cur_y)
            self.stage.set_velocity(cmd_vx, cmd_vy)
            self._record_tracking_error(ref_x, ref_y)

    def _interp_ref(self, t_query: float) -> tuple[float, float, float, float]:
        seq = self._play_seq
        lo, hi = 0, len(seq) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if seq[mid].t <= t_query:
                lo = mid
            else:
                hi = mid
        a, b = seq[lo], seq[hi]
        span = max(1e-6, b.t - a.t)
        u = max(0.0, min(1.0, (t_query - a.t) / span))
        rx = a.x + (b.x - a.x) * u
        ry = a.y + (b.y - a.y) * u
        vx = (b.x - a.x) / span
        vy = (b.y - a.y) / span
        return rx, ry, vx, vy

    def _record_tracking_error(self, ref_x: float, ref_y: float) -> None:
        sx, sy = self.stage.telemetry.x_mm, self.stage.telemetry.y_mm
        if not self.playback_trace or math.hypot(sx - self.playback_trace[-1][0], sy - self.playback_trace[-1][1]) >= 0.25:
            self.playback_trace.append((sx, sy))
        err = math.hypot(ref_x - sx, ref_y - sy)
        self._errors_abs.append(err)
        self._errors_sq.append(err * err)
        n = len(self._errors_abs)
        self.error_report = TrackingErrorReport(
            sample_count=n,
            rmse_mm=math.sqrt(sum(self._errors_sq) / n),
            max_error_mm=max(self._errors_abs),
            mean_error_mm=sum(self._errors_abs) / n,
        )


# ===========================================================================
# 模式四：智能绘图（Smart Air-Drawing & Geometric Correction）
# ===========================================================================
class SmartDrawingModeController:
    """模式四：空中体感笔尖绘图 -> 多图元自动识别规整 -> B 样条平滑与变换 -> 自动绘制。"""

    def __init__(
        self,
        stage: LowerComputerInterface,
        mech: StageMechanicalConfig,
        on_log: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.stage = stage
        self.mech = mech
        self.on_log = on_log or (lambda _: None)

        self.drawing_enabled: bool = False
        self.link_stage_live: bool = False
        self.pen_x: float = 100.0
        self.pen_y: float = 100.0
        self.pen_down: bool = False
        self.auto_pen_lift: bool = True

        self.strokes: list[list[Point2D]] = []
        self.current_stroke: list[Point2D] = []

        self.lpf_x = FirstOrderLowPass(6.0)
        self.lpf_y = FirstOrderLowPass(6.0)
        self.dz_x = AdaptiveDeadzone(3.0, 0.4)
        self.dz_y = AdaptiveDeadzone(3.0, 0.4)
        self.s_limiter = SCurveScalarLimiter(mech.max_accel_mm_s2, mech.max_jerk_mm_s3)
        self._idle_timer: float = 0.0

        self.recognized: Optional[RecognizedShape] = None
        self.transformed_points: list[Point2D] = []
        self.current_plan: Optional[MotionPlan] = None
        self.executor = SegmentPlanExecutor(stage, on_log=self.on_log)

    def start_air_drawing(self) -> None:
        self.executor.stop()
        self.drawing_enabled = True
        self._idle_timer = 0.0
        self.s_limiter.reset()

    def stop_air_drawing(self) -> None:
        self.drawing_enabled = False
        self._finish_current_stroke()
        if self.link_stage_live:
            self.stage.set_velocity(0.0, 0.0)

    def clear_canvas(self) -> None:
        self.executor.stop()
        self.strokes.clear()
        self.current_stroke.clear()
        self.recognized = None
        self.transformed_points.clear()
        self.current_plan = None
        self.pen_down = False

    def reset_pen_center(self) -> None:
        self._finish_current_stroke()
        self.pen_x = self.mech.travel_x_mm * 0.5
        self.pen_y = self.mech.travel_y_mm * 0.5
        self.pen_down = False

    def _finish_current_stroke(self) -> None:
        if len(self.current_stroke) >= 2:
            self.strokes.append(list(self.current_stroke))
        self.current_stroke.clear()
        self.pen_down = False

    def all_strokes(self) -> list[list[Point2D]]:
        out = [list(s) for s in self.strokes]
        if len(self.current_stroke) >= 2:
            out.append(list(self.current_stroke))
        return out

    def update(self, sample: ImuSample, dt: float) -> tuple[float, float]:
        self.executor.tick(dt)
        fx = self.lpf_x.update(sample.roll, dt)
        fy = self.lpf_y.update(sample.pitch, dt)
        if not self.drawing_enabled:
            return 0.0, 0.0

        ex = self.dz_x.apply(fx)
        ey = self.dz_y.apply(fy)
        eff = math.hypot(ex, ey)
        tilt_mag = math.hypot(fx, fy)
        if eff < 1e-6:
            target_spd = 0.0
            ux = uy = 0.0
        else:
            target_spd = map_tilt_to_speed(tilt_mag, DEFAULT_TILT_SPEED_CURVE, style=1)
            ux, uy = ex / eff, ey / eff

        spd = self.s_limiter.update(target_spd, dt)
        vx, vy = ux * spd, uy * spd

        nx = self.pen_x + vx * dt
        ny = self.pen_y + vy * dt
        cx, cy, _, _ = self.stage.guard.clamp_point(nx, ny)
        self.pen_x, self.pen_y = cx, cy

        if self.link_stage_live:
            self.stage.set_velocity(vx, vy)

        if self.auto_pen_lift:
            if spd > 0.65:
                self.pen_down = True
                self._idle_timer = 0.0
            else:
                self._idle_timer += dt
                if self._idle_timer >= 0.35 and self.pen_down:
                    self._finish_current_stroke()
        else:
            self.pen_down = True

        if self.pen_down:
            if (
                not self.current_stroke
                or math.hypot(self.pen_x - self.current_stroke[-1][0], self.pen_y - self.current_stroke[-1][1]) >= 0.15
            ):
                self.current_stroke.append((self.pen_x, self.pen_y))

        return vx, vy

    def recognize_latest(
        self,
        speed_mm_s: float = 30.0,
        smooth_pct: float = 20.0,
        scale_pct: float = 100.0,
        rotate_deg: float = 0.0,
        dx_mm: float = 0.0,
        dy_mm: float = 0.0,
    ) -> Optional[RecognizedShape]:
        self._finish_current_stroke()
        candidates = self.all_strokes()
        if not candidates:
            self.on_log("画布上暂无有效笔迹，请先倾斜传感器绘制图案")
            return None
        # 取弧长最长的主笔画进行几何识别
        primary = max(candidates, key=polyline_length)
        res = recognize_stroke(primary)
        if res is None:
            self.on_log("笔迹过短（需 ≥10mm 且 ≥20 点），无法识别几何图元")
            return None
        self.recognized = res
        self.apply_adjustment(speed_mm_s, smooth_pct, scale_pct, rotate_deg, dx_mm, dy_mm)
        self.on_log(f"图形识别成功：{res.description}（置信度 {res.confidence*100:.0f}%）")
        return res

    def apply_adjustment(
        self,
        speed_mm_s: float = 30.0,
        smooth_pct: float = 20.0,
        scale_pct: float = 100.0,
        rotate_deg: float = 0.0,
        dx_mm: float = 0.0,
        dy_mm: float = 0.0,
    ) -> Optional[MotionPlan]:
        if self.recognized is None:
            return None
        base_pts = list(self.recognized.ideal_points)
        if self.recognized.kind == "free":
            candidates = self.all_strokes()
            raw_pts = max(candidates, key=polyline_length) if candidates else base_pts
            base_pts = smooth_cubic_bspline(raw_pts, closed=self.recognized.closed, smooth_strength=smooth_pct)

        scale = max(0.2, min(3.0, scale_pct / 100.0))
        edited = transform_points(base_pts, scale=scale, rotate_deg=rotate_deg, dx=dx_mm, dy=dy_mm)
        self.transformed_points = edited

        # 若对标准圆仅做了等比缩放与平移，同步更新圆参数以保留圆弧插补指令优势
        is_distorted = abs(rotate_deg) > 1e-3 and self.recognized.kind != "circle"
        shape_for_plan = self.recognized
        if self.recognized.kind == "circle":
            cx0, cy0 = self.recognized.params["center"]
            r0 = float(self.recognized.params["radius"])
            shape_for_plan = RecognizedShape(
                kind="circle",
                confidence=self.recognized.confidence,
                params={
                    **self.recognized.params,
                    "center": (cx0 + dx_mm, cy0 + dy_mm),
                    "radius": r0 * scale,
                    "start_deg": float(self.recognized.params.get("start_deg", 0.0)) + rotate_deg,
                },
                ideal_points=edited,
                closed=True,
                rms_error_mm=self.recognized.rms_error_mm,
                description=self.recognized.description,
            )
            is_distorted = False

        self.current_plan = plan_from_recognized_shape(
            shape_for_plan,
            speed_mm_s=speed_mm_s,
            override_points=edited,
            travel_x=self.mech.travel_x_mm,
            travel_y=self.mech.travel_y_mm,
            fence=self.mech.fence,
            is_scaled_or_transformed=is_distorted,
        )
        return self.current_plan

    def start_auto_draw(self) -> bool:
        self.stop_air_drawing()
        if self.current_plan is None:
            self.on_log("请先点击『识别与规整』生成运动规划后再启动自动绘制")
            return False
        return self.executor.load_and_start(self.current_plan, loop_count=1, single_step=False)


# ===========================================================================
# 模式五：自动运行（Automatic Preset Trajectory & G-Code Runner）
# ===========================================================================
class AutoPresetModeController:
    """模式五：上位机生成参数化预设轨迹或解析 G-Code 脚本，自动连续/单步/循环下发工作台执行。"""

    def __init__(
        self,
        stage: LowerComputerInterface,
        mech: StageMechanicalConfig,
        on_log: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.stage = stage
        self.mech = mech
        self.on_log = on_log or (lambda _: None)
        self.current_plan: Optional[MotionPlan] = None
        self.execution_trace: list[Point2D] = []
        self.executor = SegmentPlanExecutor(stage, on_log=self.on_log)
        self.gcode_text: str = DEFAULT_DEMO_GCODE

        # 初始化默认预设轨迹预览
        self.build_preset(PRESET_CATALOG[0])

    def build_preset(
        self,
        preset_name: str,
        center_x: float = 100.0,
        center_y: float = 100.0,
        radius_mm: float = 55.0,
        secondary: float = 6.0,
        rotate_deg: float = 0.0,
        speed_mm_s: float = 32.0,
    ) -> MotionPlan:
        self.current_plan = generate_preset_plan(
            preset_name=preset_name,
            center_x=center_x,
            center_y=center_y,
            size_radius=radius_mm,
            secondary_param=secondary,
            rotate_deg=rotate_deg,
            speed_mm_s=speed_mm_s,
            travel_x=self.mech.travel_x_mm,
            travel_y=self.mech.travel_y_mm,
            fence=self.mech.fence,
        )
        return self.current_plan

    def build_from_gcode(self, gcode_script: str, default_speed: float = 30.0) -> MotionPlan:
        self.gcode_text = gcode_script
        self.current_plan = parse_mini_gcode(
            script=gcode_script,
            default_speed=default_speed,
            travel_x=self.mech.travel_x_mm,
            travel_y=self.mech.travel_y_mm,
            fence=self.mech.fence,
        )
        return self.current_plan

    def start_auto(self, loop_count: int = 1) -> bool:
        if self.current_plan is None or not self.current_plan.segments:
            self.on_log("当前预设规划为空，请先生成预设轨迹或解析 G 代码")
            return False
        self.execution_trace.clear()
        return self.executor.load_and_start(self.current_plan, loop_count=loop_count, single_step=False)

    def step_single(self) -> bool:
        return self.executor.step_once(self.current_plan)

    def update(self, dt: float) -> None:
        self.executor.tick(dt)
        if self.executor.running and not self.executor.paused:
            tx, ty = self.stage.telemetry.x_mm, self.stage.telemetry.y_mm
            if (
                not self.execution_trace
                or math.hypot(tx - self.execution_trace[-1][0], ty - self.execution_trace[-1][1]) >= 0.3
            ):
                self.execution_trace.append((tx, ty))
                if len(self.execution_trace) > 5000:
                    del self.execution_trace[:1000]
