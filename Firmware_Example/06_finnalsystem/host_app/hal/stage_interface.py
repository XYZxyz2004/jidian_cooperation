"""下位机（STM32 XY 双滚珠丝杠平台）抽象接口层、数字孪生仿真驱动与 STM32 全协议适配器。

与 `stm32_firmware/MDK-ARM/Drivers/xusb.h/.cpp` 协议 100% 字节对齐：
- 向下兼容 `04_XY_Platform_Motion_Control` 的 `0xAA | CMD | LEN | PAYLOAD | XOR | 0xFF` 帧格式；
- 升级支持浮点速度 (`0x02/0x03/0x04/0x05`)、连续二维速度流 (`0x08` + 250ms 看门狗)、
  外框与内部禁区电子围栏同步 (`0x09`)、在线运动参数配置 (`0x0A`)、故障复位 (`0x0B`)、
  扩展遥测查询 (`0x0C` -> `0xF1`) 以及指令回执 (`0xF2`)。
"""
from __future__ import annotations

import math
import struct
import threading
import time
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Callable, Optional

from ..config import ElectronicFenceConfig, StageMechanicalConfig


# ---------------------------------------------------------------------------
# 上下位机二进制协议常量（严格对齐 stm32_firmware/MDK-ARM/Drivers/xusb.h）
# ---------------------------------------------------------------------------
PROTO_HEADER = 0xAA
PROTO_TAIL = 0xFF
PROTO_MAX_DATA_LEN = 48


class StageOpcode(IntEnum):
    HOME = 0x01                 # 回零：0B
    MOVE_ABS = 0x02             # 绝对定位：12B <fff (x, y, speed_f32) [兼容 10B <ffH]
    MOVE_REL = 0x03             # 相对定位：12B <fff (dx, dy, speed_f32) [兼容 10B <ffH]
    LINE_INTERP = 0x04          # 直线插补：20B <fffff (x0, y0, x1, y1, speed_f32) [兼容 18B <ffffH]
    ARC_INTERP = 0x05           # 圆弧插补：25B <fffffBf (cx, cy, r, a0, a1, cw, speed_f32) [兼容 23B]
    EMERGENCY_STOP = 0x06       # 紧急停止：0B（立即清队列停机）
    QUERY_STATUS = 0x07         # 兼容查询：0B -> 0xF0；1B(0x01) -> 0xF1
    SET_VELOCITY = 0x08         # 连续二维速度矢量：8B <ff (vx, vy)，带 250ms 看门狗
    SET_SOFT_LIMIT = 0x09       # 电子围栏：34B <BffffBffff (外框 + 内部禁区) [兼容 16B <ffff]
    SET_MOTION_CFG = 0x0A       # 在线运动参数：14B <fffbb (max_vel, acc, inter_step, x_dir, y_dir)
    CLEAR_ERROR = 0x0B          # 故障复位清除：0B
    QUERY_EXT_STATUS = 0x0C     # 扩展遥测查询：0B -> 0xF1

    STATUS_RESPONSE = 0xF0      # 兼容状态帧：10B <ffBB (x, y, status, error)
    EXT_STATUS_RESPONSE = 0xF1  # 扩展遥测帧：22B <ffffBBBBBB (x,y,vx,vy,st,err,lim,flg,qu,qc)
    ACK_RESPONSE = 0xF2         # 指令回执帧：2B <BB (acked_cmd, err_code)


class StageStateCode(IntEnum):
    IDLE = 0x00              # 空闲到位
    HOMING = 0x01            # 两段回零寻参中
    INTERPOLATING = 0x02     # 直线/圆弧/闭环插补执行中
    MOVING_DIRECT = 0x03     # 点位/连续速度移动中
    FENCE_BLOCKED = 0x04     # 触发电子围栏/禁区保护拦截
    ERROR_LIMIT = 0xFF       # 硬件限位或驱动故障


class StageErrorCode(IntEnum):
    NONE = 0x00
    LIMIT_X_MIN = 0x01
    LIMIT_X_MAX = 0x02
    LIMIT_Y_MIN = 0x03
    LIMIT_Y_MAX = 0x04
    SOFT_LIMIT = 0x05
    KEEPOUT_ZONE = 0x06
    VEL_WATCHDOG = 0x07
    QUEUE_FULL = 0x08
    INVALID_PARAM = 0x09
    USB_DISCONNECT = 0x0A
    BUSY_FAULT = 0x0B


STAGE_STATE_LABELS: dict[int, str] = {
    StageStateCode.IDLE: "空闲就绪",
    StageStateCode.HOMING: "两段回零中",
    StageStateCode.INTERPOLATING: "插补运行中",
    StageStateCode.MOVING_DIRECT: "点位/速度运动",
    StageStateCode.FENCE_BLOCKED: "电子围栏拦截",
    StageStateCode.ERROR_LIMIT: "硬件限位故障",
}

STAGE_ERROR_LABELS: dict[int, str] = {
    StageErrorCode.NONE: "正常",
    StageErrorCode.LIMIT_X_MIN: "X下限位触发",
    StageErrorCode.LIMIT_X_MAX: "X上限位触发",
    StageErrorCode.LIMIT_Y_MIN: "Y下限位触发",
    StageErrorCode.LIMIT_Y_MAX: "Y上限位触发",
    StageErrorCode.SOFT_LIMIT: "触碰外边界围栏",
    StageErrorCode.KEEPOUT_ZONE: "触碰内部电子禁区",
    StageErrorCode.VEL_WATCHDOG: "速度流看门狗超时停机",
    StageErrorCode.QUEUE_FULL: "下位机轨迹队列满",
    StageErrorCode.INVALID_PARAM: "非法指令参数",
    StageErrorCode.USB_DISCONNECT: "USB断线保护停机",
    StageErrorCode.BUSY_FAULT: "故障锁定中(请先清故障)",
}


def encode_reserved_frame(opcode: StageOpcode, payload: bytes = b"") -> bytes:
    """按协议规范打包二进制帧：`0xAA | CMD | LEN | PAYLOAD | XOR | 0xFF`。"""
    cmd = int(opcode) & 0xFF
    length = len(payload) & 0xFF
    xor_sum = cmd ^ length
    for b in payload:
        xor_sum ^= b
    return bytes([PROTO_HEADER, cmd, length]) + payload + bytes([xor_sum & 0xFF, PROTO_TAIL])


def decode_protocol_frame(frame: bytes) -> tuple[int, bytes]:
    """解包并校验单帧二进制协议数据，返回 (cmd, payload)。"""
    if len(frame) < 5:
        raise ValueError("Frame too short")
    if frame[0] != PROTO_HEADER or frame[-1] != PROTO_TAIL:
        raise ValueError("Invalid header/tail")
    cmd = frame[1]
    ln = frame[2]
    if ln > PROTO_MAX_DATA_LEN or len(frame) != ln + 5:
        raise ValueError("Invalid frame length")
    payload = frame[3:3 + ln]
    xor_calc = cmd ^ ln
    for b in payload:
        xor_calc ^= b
    if (xor_calc & 0xFF) != frame[3 + ln]:
        raise ValueError("Checksum mismatch")
    return cmd, payload


@dataclass
class StageTelemetry:
    """下位机工作台遥测快照（兼容 0xF0 与 0xF1 扩展遥测）。"""

    x_mm: float = 0.0
    y_mm: float = 0.0
    vx_mm_s: float = 0.0
    vy_mm_s: float = 0.0
    state: StageStateCode = StageStateCode.IDLE
    error_code: int = 0
    is_open_loop_est: bool = True
    fence_triggered: bool = False
    fence_reason: str = ""
    limit_mask: int = 0
    is_homed: bool = False
    queue_used: int = 0
    queue_cap: int = 32
    last_ack: Optional[tuple[int, int]] = None
    timestamp: float = field(default_factory=time.time)

    @property
    def speed_mm_s(self) -> float:
        return math.hypot(self.vx_mm_s, self.vy_mm_s)

    @property
    def state_text(self) -> str:
        return STAGE_STATE_LABELS.get(int(self.state), f"未知({int(self.state)})")

    @property
    def error_text(self) -> str:
        return STAGE_ERROR_LABELS.get(int(self.error_code), f"错误码(0x{int(self.error_code):02X})")


@dataclass
class StageCommandRecord:
    """协议指令审计记录（供界面实时监视逻辑指令与十六进制协议帧）。"""

    timestamp: float
    opcode_name: str
    summary: str
    reserved_hex: str


# ---------------------------------------------------------------------------
# 虚拟电子围栏几何校验器（与下位机 XYplatform::ClampPointToFence 同构）
# ---------------------------------------------------------------------------
class ElectronicFenceGuard:
    """在指令下发至下位机前执行工作空间边界裁剪与内部禁区碰撞拦截。"""

    def __init__(self, mech: StageMechanicalConfig) -> None:
        self.mech = mech

    @property
    def cfg(self) -> ElectronicFenceConfig:
        return self.mech.fence

    def clamp_point(self, x: float, y: float) -> tuple[float, float, bool, str]:
        lo_x = self.cfg.min_x if self.cfg.enabled else 0.0
        hi_x = min(self.mech.travel_x_mm, self.cfg.max_x if self.cfg.enabled else self.mech.travel_x_mm)
        lo_y = self.cfg.min_y if self.cfg.enabled else 0.0
        hi_y = min(self.mech.travel_y_mm, self.cfg.max_y if self.cfg.enabled else self.mech.travel_y_mm)

        triggered = False
        reason = ""
        cx, cy = x, y
        if cx < lo_x or cx > hi_x or cy < lo_y or cy > hi_y:
            cx = min(max(cx, lo_x), hi_x)
            cy = min(max(cy, lo_y), hi_y)
            triggered = True
            reason = f"越过外边界围栏 [{lo_x:.0f},{hi_x:.0f}]×[{lo_y:.0f},{hi_y:.0f}] mm"

        if self.cfg.enabled and self.cfg.keepout_enabled:
            kx0 = min(self.cfg.keepout_x0, self.cfg.keepout_x1)
            kx1 = max(self.cfg.keepout_x0, self.cfg.keepout_x1)
            ky0 = min(self.cfg.keepout_y0, self.cfg.keepout_y1)
            ky1 = max(self.cfg.keepout_y0, self.cfg.keepout_y1)
            if kx0 < cx < kx1 and ky0 < cy < ky1:
                dists = [
                    (abs(cx - kx0), kx0, cy),
                    (abs(kx1 - cx), kx1, cy),
                    (abs(cy - ky0), cx, ky0),
                    (abs(ky1 - cy), cx, ky1),
                ]
                _, cx, cy = min(dists, key=lambda item: item[0])
                triggered = True
                reason = f"触碰内部电子禁区 [{kx0:.0f},{kx1:.0f}]×[{ky0:.0f},{ky1:.0f}] mm"

        return cx, cy, triggered, reason

    def segment_hits_keepout(self, x0: float, y0: float, x1: float, y1: float, samples: int = 16) -> bool:
        if not (self.cfg.enabled and self.cfg.keepout_enabled):
            return False
        kx0 = min(self.cfg.keepout_x0, self.cfg.keepout_x1)
        kx1 = max(self.cfg.keepout_x0, self.cfg.keepout_x1)
        ky0 = min(self.cfg.keepout_y0, self.cfg.keepout_y1)
        ky1 = max(self.cfg.keepout_y0, self.cfg.keepout_y1)
        for i in range(samples + 1):
            t = i / samples
            px = x0 + (x1 - x0) * t
            py = y0 + (y1 - y0) * t
            if kx0 < px < kx1 and ky0 < py < ky1:
                return True
        return False


# ---------------------------------------------------------------------------
# 下位机通信抽象基类
# ---------------------------------------------------------------------------
class LowerComputerInterface(ABC):
    """上位机与 STM32 下位机之间的统一抽象通信接口。"""

    driver_name: str = "AbstractStageDriver"
    is_virtual: bool = True

    def __init__(self, mech: Optional[StageMechanicalConfig] = None) -> None:
        self.mech = mech or StageMechanicalConfig()
        self.guard = ElectronicFenceGuard(self.mech)
        self.connected: bool = False
        self.telemetry = StageTelemetry()
        self.command_log: deque[StageCommandRecord] = deque(maxlen=300)
        self._listeners: list[Callable[[StageTelemetry], None]] = []

    def add_telemetry_listener(self, callback: Callable[[StageTelemetry], None]) -> None:
        self._listeners.append(callback)

    def _notify_telemetry(self, tel: StageTelemetry) -> None:
        self.telemetry = tel
        for cb in list(self._listeners):
            try:
                cb(tel)
            except Exception:
                pass

    def _record_cmd(self, opcode: StageOpcode, payload: bytes, summary: str) -> bytes:
        frame = encode_reserved_frame(opcode, payload)
        rec = StageCommandRecord(
            timestamp=time.time(),
            opcode_name=opcode.name,
            summary=summary,
            reserved_hex=frame.hex(" ").upper(),
        )
        self.command_log.append(rec)
        return frame

    def sync_soft_limits(self) -> bool:
        """下发电子围栏与内部禁区参数至下位机（CMD_SET_SOFT_LIMIT 0x09, 34B）。"""
        if not self.connected:
            return False
        f = self.mech.fence
        payload = struct.pack(
            "<BffffBffff",
            1 if f.enabled else 0,
            float(f.min_x),
            float(f.max_x),
            float(f.min_y),
            float(f.max_y),
            1 if f.keepout_enabled else 0,
            float(f.keepout_x0),
            float(f.keepout_y0),
            float(f.keepout_x1),
            float(f.keepout_y1),
        )
        self._record_cmd(
            StageOpcode.SET_SOFT_LIMIT,
            payload,
            f"SOFT_LIMIT 外框[{f.min_x:.0f},{f.max_x:.0f}]×[{f.min_y:.0f},{f.max_y:.0f}] 禁区={'开' if f.keepout_enabled else '关'}",
        )
        return True

    def set_motion_config(
        self,
        max_vel: Optional[float] = None,
        acc: Optional[float] = None,
        inter_step: float = 0.1,
        x_dir: int = 1,
        y_dir: int = 1,
    ) -> bool:
        """在线下发最大速度、加速度、插补步长与轴方向配置（CMD_SET_MOTION_CFG 0x0A, 14B）。"""
        if not self.connected:
            return False
        mv = float(self.mech.max_speed_mm_s if max_vel is None else max_vel)
        ac = float(self.mech.max_accel_mm_s2 if acc is None else acc)
        payload = struct.pack("<fffbb", mv, ac, float(inter_step), 1 if x_dir >= 0 else -1, 1 if y_dir >= 0 else -1)
        self._record_cmd(
            StageOpcode.SET_MOTION_CFG,
            payload,
            f"MOTION_CFG Vmax={mv:.1f} Acc={ac:.0f} Step={inter_step:.2f}",
        )
        return True

    def clear_error(self) -> bool:
        """清除下位机硬件限位/看门狗故障状态（CMD_CLEAR_ERROR 0x0B, 0B）。"""
        if not self.connected:
            return False
        self._record_cmd(StageOpcode.CLEAR_ERROR, b"", "CLEAR_ERROR 清除下位机故障锁定")
        return True

    @abstractmethod
    def connect(self, endpoint: str = "", baudrate: int = 115200) -> tuple[bool, str]:
        """建立与下位机（或仿真器）的连接。"""

    @abstractmethod
    def disconnect(self) -> None:
        """断开下位机连接。"""

    @abstractmethod
    def home(self) -> bool:
        """触发 XY 双轴两段回零寻参（CMD_HOME 0x01）。"""

    @abstractmethod
    def emergency_stop(self) -> bool:
        """立即紧急停止所有轴运动并清空队列（CMD_STOP 0x06）。"""

    @abstractmethod
    def move_abs(self, x_mm: float, y_mm: float, speed_mm_s: float) -> bool:
        """移动到绝对坐标点（CMD_MOVE_ABS 0x02）。"""

    @abstractmethod
    def move_rel(self, dx_mm: float, dy_mm: float, speed_mm_s: float) -> bool:
        """相对当前位置增量步进（CMD_MOVE_REL 0x03）。"""

    @abstractmethod
    def set_velocity(self, vx_mm_s: float, vy_mm_s: float) -> bool:
        """设置连续二维速度矢量（CMD_SET_VELOCITY 0x08，带 250ms 看门狗）。"""

    @abstractmethod
    def line_interp(self, x0: float, y0: float, x1: float, y1: float, speed_mm_s: float) -> bool:
        """执行双轴直线插补（CMD_LINE_INTERP 0x04）。"""

    @abstractmethod
    def arc_interp(
        self,
        cx: float,
        cy: float,
        radius: float,
        start_deg: float,
        end_deg: float,
        clockwise: bool,
        speed_mm_s: float,
    ) -> bool:
        """执行双轴圆弧插补（CMD_ARC_INTERP 0x05）。"""

    @abstractmethod
    def poll(self, dt: float) -> StageTelemetry:
        """主循环周期驱动接口：推进仿真动力学或轮询下位机串口状态帧。"""


# ---------------------------------------------------------------------------
# 实现 1：双滚珠丝杠 XY 工作台数字孪生仿真驱动（默认激活）
# ---------------------------------------------------------------------------
@dataclass
class _SimSegment:
    x0: float
    y0: float
    x1: float
    y1: float
    speed: float
    length: float
    state_code: StageStateCode
    progressed: float = 0.0


class VirtualStageDriver(LowerComputerInterface):
    """高精度数字孪生工作台：模拟双滚珠丝杠步进运动学、插补队列与电子围栏。"""

    driver_name = "数字孪生虚拟工作台 (内置仿真)"
    is_virtual = True

    def __init__(self, mech: Optional[StageMechanicalConfig] = None) -> None:
        super().__init__(mech)
        self._x = 100.0
        self._y = 100.0
        self._vx = 0.0
        self._vy = 0.0
        self._vel_mode_active = False
        self._vel_cmd_timeout = 0.0
        self._target_vx = 0.0
        self._target_vy = 0.0
        self._segments: deque[_SimSegment] = deque()
        self._state = StageStateCode.IDLE
        self._error_code = 0
        self._is_homed = True
        self._fence_flag = False
        self._fence_msg = ""
        self.connected = True
        self.telemetry = StageTelemetry(
            x_mm=self._x, y_mm=self._y, state=StageStateCode.IDLE, is_homed=True
        )

    def connect(self, endpoint: str = "virtual://xy-stage", baudrate: int = 115200) -> tuple[bool, str]:
        self.connected = True
        self._notify_telemetry(self._snapshot())
        return True, f"已连接数字孪生虚拟 XY 工作台（行程 {self.mech.travel_x_mm:.0f}×{self.mech.travel_y_mm:.0f} mm）"

    def disconnect(self) -> None:
        self.emergency_stop()
        self.connected = False

    def set_position_immediate(self, x_mm: float, y_mm: float) -> None:
        cx, cy, _, _ = self.guard.clamp_point(x_mm, y_mm)
        self._x, self._y = cx, cy
        self._vx = self._vy = 0.0
        self._segments.clear()
        self._vel_mode_active = False
        self._state = StageStateCode.IDLE
        self._notify_telemetry(self._snapshot())

    def clear_error(self) -> bool:
        if not super().clear_error():
            return False
        self._error_code = 0
        self._fence_flag = False
        self._fence_msg = ""
        if self._state == StageStateCode.ERROR_LIMIT:
            self._state = StageStateCode.IDLE
        self._notify_telemetry(self._snapshot())
        return True

    def home(self) -> bool:
        if not self.connected:
            return False
        self._record_cmd(StageOpcode.HOME, b"", "HOME 双轴两段回零寻参 -> (0.0, 0.0)")
        self._vel_mode_active = False
        self._segments.clear()
        self._error_code = 0
        self._enqueue_line(self._x, self._y, 0.0, 0.0, self.mech.home_speed_mm_s, StageStateCode.HOMING, bypass_fence=True)
        self._is_homed = True
        return True

    def emergency_stop(self) -> bool:
        self._record_cmd(StageOpcode.EMERGENCY_STOP, b"", "STOP 紧急停止并清空运动队列")
        self._segments.clear()
        self._vel_mode_active = False
        self._vx = self._vy = 0.0
        self._target_vx = self._target_vy = 0.0
        self._state = StageStateCode.IDLE
        self._notify_telemetry(self._snapshot())
        return True

    def move_abs(self, x_mm: float, y_mm: float, speed_mm_s: float) -> bool:
        if not self.connected:
            return False
        spd = max(0.1, min(float(speed_mm_s), self.mech.max_speed_mm_s))
        cx, cy, trig, reason = self.guard.clamp_point(x_mm, y_mm)
        self._fence_flag, self._fence_msg = trig, reason
        payload = struct.pack("<fff", cx, cy, spd)
        self._record_cmd(StageOpcode.MOVE_ABS, payload, f"MOVE_ABS -> ({cx:.2f}, {cy:.2f}) @ {spd:.2f} mm/s")
        self._vel_mode_active = False
        self._segments.clear()
        self._enqueue_line(self._x, self._y, cx, cy, spd, StageStateCode.MOVING_DIRECT)
        return True

    def move_rel(self, dx_mm: float, dy_mm: float, speed_mm_s: float) -> bool:
        if not self.connected:
            return False
        spd = max(0.1, min(float(speed_mm_s), self.mech.max_speed_mm_s))
        tx, ty = self._x + dx_mm, self._y + dy_mm
        cx, cy, trig, reason = self.guard.clamp_point(tx, ty)
        self._fence_flag, self._fence_msg = trig, reason
        adx, ady = cx - self._x, cy - self._y
        payload = struct.pack("<fff", adx, ady, spd)
        self._record_cmd(StageOpcode.MOVE_REL, payload, f"MOVE_REL Δ({adx:+.3f}, {ady:+.3f}) @ {spd:.2f} mm/s")
        self._vel_mode_active = False
        self._segments.clear()
        self._enqueue_line(self._x, self._y, cx, cy, spd, StageStateCode.MOVING_DIRECT)
        return True

    def set_velocity(self, vx_mm_s: float, vy_mm_s: float) -> bool:
        if not self.connected:
            return False
        mag = math.hypot(vx_mm_s, vy_mm_s)
        if mag > self.mech.max_speed_mm_s and mag > 1e-6:
            scale = self.mech.max_speed_mm_s / mag
            vx_mm_s *= scale
            vy_mm_s *= scale
        if math.hypot(vx_mm_s - self._target_vx, vy_mm_s - self._target_vy) > 1.2 or (
            mag < 0.05 and math.hypot(self._target_vx, self._target_vy) >= 0.05
        ):
            payload = struct.pack("<ff", vx_mm_s, vy_mm_s)
            self._record_cmd(
                StageOpcode.SET_VELOCITY,
                payload,
                f"SET_VEL V=({vx_mm_s:+.1f}, {vy_mm_s:+.1f}) mm/s",
            )
        self._segments.clear()
        self._target_vx = vx_mm_s
        self._target_vy = vy_mm_s
        self._vel_mode_active = True
        self._vel_cmd_timeout = 0.25
        return True

    def line_interp(self, x0: float, y0: float, x1: float, y1: float, speed_mm_s: float) -> bool:
        if not self.connected:
            return False
        spd = max(0.1, min(float(speed_mm_s), self.mech.max_speed_mm_s))
        cx0, cy0, _, _ = self.guard.clamp_point(x0, y0)
        cx1, cy1, trig, reason = self.guard.clamp_point(x1, y1)
        if self.guard.segment_hits_keepout(cx0, cy0, cx1, cy1):
            self._fence_flag = True
            self._fence_msg = "直线插补路径穿越内部电子禁区，已拦截该段"
            return False
        self._fence_flag, self._fence_msg = trig, reason
        payload = struct.pack("<fffff", cx0, cy0, cx1, cy1, spd)
        self._record_cmd(
            StageOpcode.LINE_INTERP,
            payload,
            f"LINE ({cx0:.1f},{cy0:.1f})->({cx1:.1f},{cy1:.1f}) @ {spd:.2f} mm/s",
        )
        self._vel_mode_active = False
        self._segments.clear()
        if math.hypot(cx0 - self._x, cy0 - self._y) > 0.05:
            self._enqueue_line(self._x, self._y, cx0, cy0, spd, StageStateCode.MOVING_DIRECT)
        self._enqueue_line(cx0, cy0, cx1, cy1, spd, StageStateCode.INTERPOLATING)
        return True

    def arc_interp(
        self,
        cx: float,
        cy: float,
        radius: float,
        start_deg: float,
        end_deg: float,
        clockwise: bool,
        speed_mm_s: float,
    ) -> bool:
        if not self.connected or radius <= 0.05:
            return False
        spd = max(0.1, min(float(speed_mm_s), self.mech.max_speed_mm_s))
        payload = struct.pack(
            "<fffffBf",
            cx,
            cy,
            radius,
            start_deg,
            end_deg,
            1 if clockwise else 0,
            spd,
        )
        self._record_cmd(
            StageOpcode.ARC_INTERP,
            payload,
            f"ARC C=({cx:.1f},{cy:.1f}) R={radius:.1f} [{start_deg:.0f}°->{end_deg:.0f}°] {'CW' if clockwise else 'CCW'} @ {spd:.2f}",
        )
        self._vel_mode_active = False
        self._segments.clear()

        span = (start_deg - end_deg) if clockwise else (end_deg - start_deg)
        span %= 360.0
        if abs(end_deg - start_deg) >= 359.9 or span < 1e-4:
            span = 360.0
        steps = max(12, int(math.ceil(span / 4.0)))
        sx = cx + radius * math.cos(math.radians(start_deg))
        sy = cy + radius * math.sin(math.radians(start_deg))
        sx, sy, _, _ = self.guard.clamp_point(sx, sy)
        if math.hypot(sx - self._x, sy - self._y) > 0.05:
            self._enqueue_line(self._x, self._y, sx, sy, spd, StageStateCode.MOVING_DIRECT)

        px, py = sx, sy
        any_trig = False
        last_reason = ""
        for i in range(1, steps + 1):
            ang = start_deg + (-span if clockwise else span) * (i / steps)
            nx = cx + radius * math.cos(math.radians(ang))
            ny = cy + radius * math.sin(math.radians(ang))
            nx, ny, trig, reason = self.guard.clamp_point(nx, ny)
            if trig:
                any_trig = True
                last_reason = reason
            self._enqueue_line(px, py, nx, ny, spd, StageStateCode.INTERPOLATING)
            px, py = nx, ny
        self._fence_flag, self._fence_msg = any_trig, last_reason
        return True

    def _enqueue_line(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        speed: float,
        code: StageStateCode,
        bypass_fence: bool = False,
    ) -> None:
        if not bypass_fence:
            x1, y1, trig, reason = self.guard.clamp_point(x1, y1)
            if trig:
                self._fence_flag, self._fence_msg = True, reason
        dist = math.hypot(x1 - x0, y1 - y0)
        if dist < 1e-6:
            return
        self._segments.append(_SimSegment(x0, y0, x1, y1, max(0.1, speed), dist, code))
        self._state = code

    def poll(self, dt: float) -> StageTelemetry:
        if not self.connected:
            return self.telemetry
        dt = max(1e-4, min(dt, 0.2))

        if self._vel_mode_active:
            self._vel_cmd_timeout -= dt
            if self._vel_cmd_timeout <= 0.0:
                self._target_vx = self._target_vy = 0.0
                self._vel_mode_active = False

            max_dv = self.mech.max_accel_mm_s2 * dt
            dvx = self._target_vx - self._vx
            dvy = self._target_vy - self._vy
            dv_norm = math.hypot(dvx, dvy)
            if dv_norm > max_dv and dv_norm > 1e-9:
                k = max_dv / dv_norm
                self._vx += dvx * k
                self._vy += dvy * k
            else:
                self._vx = self._target_vx
                self._vy = self._target_vy

            if math.hypot(self._vx, self._vy) > 0.02:
                nx = self._x + self._vx * dt
                ny = self._y + self._vy * dt
                cx, cy, trig, reason = self.guard.clamp_point(nx, ny)
                if abs(cx - nx) > 1e-6:
                    self._vx = 0.0
                if abs(cy - ny) > 1e-6:
                    self._vy = 0.0
                self._x, self._y = cx, cy
                self._fence_flag, self._fence_msg = trig, reason
                self._state = StageStateCode.FENCE_BLOCKED if trig else StageStateCode.MOVING_DIRECT
            else:
                self._vx = self._vy = 0.0
                self._state = StageStateCode.IDLE

        elif self._segments:
            budget = dt
            prev_x, prev_y = self._x, self._y
            while self._segments and budget > 1e-6:
                seg = self._segments[0]
                self._state = seg.state_code
                remain = seg.length - seg.progressed
                step = seg.speed * budget
                if step >= remain:
                    budget -= remain / seg.speed
                    self._x, self._y = seg.x1, seg.y1
                    self._segments.popleft()
                else:
                    seg.progressed += step
                    budget = 0.0
                    ratio = seg.progressed / seg.length
                    self._x = seg.x0 + (seg.x1 - seg.x0) * ratio
                    self._y = seg.y0 + (seg.y1 - seg.y0) * ratio
            self._vx = (self._x - prev_x) / dt
            self._vy = (self._y - prev_y) / dt
            if not self._segments:
                self._vx = self._vy = 0.0
                self._state = StageStateCode.IDLE
        else:
            self._vx = self._vy = 0.0
            if self._state != StageStateCode.ERROR_LIMIT:
                self._state = StageStateCode.IDLE

        snap = self._snapshot()
        self._notify_telemetry(snap)
        return snap

    def _snapshot(self) -> StageTelemetry:
        return StageTelemetry(
            x_mm=self._x,
            y_mm=self._y,
            vx_mm_s=self._vx,
            vy_mm_s=self._vy,
            state=self._state,
            error_code=self._error_code,
            is_open_loop_est=True,
            fence_triggered=self._fence_flag,
            fence_reason=self._fence_msg,
            is_homed=self._is_homed,
            queue_used=len(self._segments),
            queue_cap=32,
            timestamp=time.time(),
        )


# ---------------------------------------------------------------------------
# 实现 2：STM32 下位机全协议驱动（支持协议桩仿真与 USB-CDC 实机直连）
# ---------------------------------------------------------------------------
class ReservedStm32StageDriver(VirtualStageDriver):
    """STM32F407 下位机 USB-CDC 通信驱动（同时支持离线协议桩与实机物理串口）。

    - `enable_physical_serial=False`（默认离线预留态）：生成全部 0x01~0x0C 标准协议帧
      并推入协议审计日志，内部运行影子动力学以便无硬件联调；
    - `enable_physical_serial=True`（实机连接态）：打开 STM32 USB-CDC 串口，直接收发
      `0x01~0x0C` 下行帧（含 `0x08` 连续速度流与 30Hz 看门狗保活）并解析 `0xF0/0xF1/0xF2` 上行帧。
    """

    driver_name = "STM32 下位机协议驱动 (预留桩/USB-CDC)"
    is_virtual = False

    def __init__(
        self,
        mech: Optional[StageMechanicalConfig] = None,
        enable_physical_serial: bool = False,
    ) -> None:
        super().__init__(mech)
        self.enable_physical_serial = enable_physical_serial
        self.endpoint = "RESERVED_STM32_USB_CDC"
        self.baudrate = 115200
        self._ser = None
        self._io_lock = threading.Lock()
        self._rx_buf = bytearray()
        self._last_status_poll = 0.0
        self._last_vel_tx = 0.0
        self._last_ack: Optional[tuple[int, int]] = None

    def connect(self, endpoint: str = "RESERVED", baudrate: int = 115200) -> tuple[bool, str]:
        self.endpoint = endpoint or "RESERVED_STM32_USB_CDC"
        self.baudrate = baudrate
        if not self.enable_physical_serial or self.endpoint.startswith("RESERVED"):
            self.connected = True
            self._notify_telemetry(self._snapshot())
            return (
                True,
                f"已挂载【STM32 协议桩】（端点={self.endpoint}，已对齐 0x01~0x0C / 0xF0~0xF2 全协议）",
            )

        try:
            import serial

            self._ser = serial.Serial(self.endpoint, self.baudrate, timeout=0.02, write_timeout=0.5)
            self.connected = True
            self._rx_buf.clear()
            # 联机后自动同步上位机运动上限与电子围栏参数至 STM32
            self.set_motion_config(self.mech.max_speed_mm_s, self.mech.max_accel_mm_s2, 0.1, 1, 1)
            self.sync_soft_limits()
            return True, f"已连接 STM32 下位机 USB-CDC {self.endpoint} @ {self.baudrate}（已同步围栏与限速）"
        except Exception as exc:
            self.connected = False
            return False, f"STM32 串口连接失败：{exc}"

    def disconnect(self) -> None:
        with self._io_lock:
            if self._ser is not None:
                try:
                    if self._ser.is_open:
                        self._ser.write(encode_reserved_frame(StageOpcode.EMERGENCY_STOP))
                        self._ser.flush()
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
        super().disconnect()

    def _record_cmd(self, opcode: StageOpcode, payload: bytes, summary: str) -> bytes:
        tag = "[STM32-USB]" if (self.enable_physical_serial and self._ser is not None) else "[STM32协议桩]"
        frame = super()._record_cmd(opcode, payload, f"{tag} {summary}")
        self._dispatch_reserved_frame(frame, opcode)
        return frame

    def _write_raw(self, frame: bytes) -> None:
        if not self.enable_physical_serial or self._ser is None:
            return
        with self._io_lock:
            try:
                if self._ser.is_open:
                    self._ser.write(frame)
            except Exception:
                self.connected = False

    def _dispatch_reserved_frame(self, frame: bytes, opcode: StageOpcode) -> None:
        """实机联调时直接将标准二进制帧写入 STM32 USB-CDC 串口（含 0x08 连续速度流）。"""
        self._write_raw(frame)
        if opcode == StageOpcode.SET_VELOCITY:
            self._last_vel_tx = time.perf_counter()

    def poll(self, dt: float) -> StageTelemetry:
        if not self.enable_physical_serial or self._ser is None:
            return super().poll(dt)

        now = time.perf_counter()

        # 连续速度模式 0x08 喂狗保活（<= 80ms 周期，远小于下位机 250ms 看门狗阈值）
        if self._vel_mode_active and (now - self._last_vel_tx) >= 0.06:
            self._last_vel_tx = now
            vel_frame = encode_reserved_frame(
                StageOpcode.SET_VELOCITY,
                struct.pack("<ff", float(self._target_vx), float(self._target_vy)),
            )
            self._write_raw(vel_frame)

        # 20Hz 轮询 0x0C 扩展遥测帧（0xF1），同时兼容 0xF0/0xF2
        if (now - self._last_status_poll) >= 0.05:
            self._last_status_poll = now
            with self._io_lock:
                try:
                    self._ser.write(encode_reserved_frame(StageOpcode.QUERY_EXT_STATUS))
                    waiting = self._ser.in_waiting
                    chunk = self._ser.read(waiting) if waiting else b""
                except Exception:
                    chunk = b""
            if chunk:
                self._parse_stm32_rx(chunk)
        return self.telemetry

    def _parse_stm32_rx(self, chunk: bytes) -> None:
        self._rx_buf.extend(chunk)
        buf = self._rx_buf
        while len(buf) >= 5:
            if buf[0] != PROTO_HEADER:
                idx = buf.find(PROTO_HEADER)
                if idx < 0:
                    buf.clear()
                    break
                del buf[:idx]
                if len(buf) < 5:
                    break

            cmd = buf[1]
            ln = buf[2]
            if ln > PROTO_MAX_DATA_LEN:
                del buf[0]
                continue

            total = ln + 5
            if len(buf) < total:
                break
            if buf[total - 1] != PROTO_TAIL:
                del buf[0]
                continue

            xor_calc = cmd ^ ln
            for b in buf[3:3 + ln]:
                xor_calc ^= b
            if (xor_calc & 0xFF) != buf[3 + ln]:
                del buf[0]
                continue

            payload = bytes(buf[3:3 + ln])
            del buf[:total]

            if cmd == int(StageOpcode.EXT_STATUS_RESPONSE) and len(payload) >= 22:
                x, y, vx, vy, st, err, lim, flg, qu, qc = struct.unpack_from("<ffffBBBBBB", payload, 0)
                code = StageStateCode(st) if st in StageStateCode._value2member_map_ else StageStateCode.IDLE
                self._x, self._y, self._vx, self._vy = x, y, vx, vy
                self._state = code
                self._error_code = err
                self._is_homed = bool(flg & 0x01)
                fence_hit = bool(flg & 0x02)
                self._notify_telemetry(
                    StageTelemetry(
                        x_mm=x,
                        y_mm=y,
                        vx_mm_s=vx,
                        vy_mm_s=vy,
                        state=code,
                        error_code=err,
                        is_open_loop_est=True,
                        fence_triggered=fence_hit,
                        fence_reason=STAGE_ERROR_LABELS.get(err, "") if fence_hit else "",
                        limit_mask=lim,
                        is_homed=self._is_homed,
                        queue_used=qu,
                        queue_cap=qc,
                        last_ack=self._last_ack,
                    )
                )
            elif cmd == int(StageOpcode.STATUS_RESPONSE) and len(payload) >= 10:
                x, y, st, err = struct.unpack_from("<ffBB", payload, 0)
                code = StageStateCode(st) if st in StageStateCode._value2member_map_ else StageStateCode.IDLE
                self._x, self._y = x, y
                self._state = code
                self._error_code = err
                self._notify_telemetry(
                    StageTelemetry(
                        x_mm=x,
                        y_mm=y,
                        state=code,
                        error_code=err,
                        is_open_loop_est=True,
                        last_ack=self._last_ack,
                    )
                )
            elif cmd == int(StageOpcode.ACK_RESPONSE) and len(payload) >= 2:
                acked_cmd, err = struct.unpack_from("<BB", payload, 0)
                self._last_ack = (acked_cmd, err)
