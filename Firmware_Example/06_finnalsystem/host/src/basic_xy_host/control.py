"""J18 任务会话、请求匹配和运动准入。运动来源只用于 PC 界面显示。"""
from __future__ import annotations

import secrets
import time
from dataclasses import dataclass
from enum import Enum

from .protocol import (
    F1_RESERVED_FLAG, F3_RESERVED_MODE, CommandType as Cmd, ControlStatus,
    ExtendedPlatformStatus, MotionPath, PlatformStatus, _f32,
)


PLATFORM_NAMES = ("空闲", "点位", "旧版状态", "回零", "直线", "圆弧", "闭环", "故障")
AXIS_NAMES = ("空闲", "速度", "位置", "故障")
HOME_NAMES = ("等待", "退出限位", "快寻", "退让", "慢寻", "工作零点", "完成")
TASK_NAMES = ("无任务", "执行中", "已完成", "已中断", "故障")
QUERIES = (Cmd.QUERY_STATUS, Cmd.QUERY_EXT_STATUS, Cmd.QUERY_CONTROL)
CONFIG = (Cmd.SET_SOFT_LIMIT, Cmd.SET_MOTION_CFG)
MOVES = (Cmd.MOVE_ABS, Cmd.MOVE_REL)
TASK_COMMANDS = (*MOVES, Cmd.SUBMIT_TASK)
FRESH_SECONDS = 1.5


class MotionState(Enum):
    NOT_READY = "未就绪"
    IDLE = "空闲"
    WAIT_ACK = "等待回执"
    RUNNING = "执行中"
    ERROR = "异常"


@dataclass
class MotionTask:
    session_id: int
    request_id: int | None
    task_id: int | None
    path: MotionPath | None
    frame: bytes
    state: str = "等待回执"
    detail: str = ""
    move_target: tuple[float, float] | None = None

    @property
    def is_move(self) -> bool:
        return self.path is None

    @property
    def label(self) -> str:
        if self.is_move:
            return "相对点位" if self.frame[1] == Cmd.MOVE_REL else "绝对点位"
        return f"任务 #{self.task_id}"

    @property
    def endpoint(self) -> tuple[float, float]:
        if self.path is not None:
            return self.path.endpoint
        if self.move_target is None:
            raise ValueError("点位任务缺少执行时目标")
        return self.move_target

    def at_endpoint(self, st: ExtendedPlatformStatus) -> bool:
        x, y = self.endpoint
        return abs(st.x - x) <= 0.05 and abs(st.y - y) <= 0.05

    def segment_label(self, status: ControlStatus) -> str:
        """以 F3 的实际段数为准。已经位于起点时固件可省略首段定位。"""
        if status.platform_mode:
            return {1: "点位到起点", 4: "直线插补", 5: "圆弧插补"}.get(
                status.platform_mode, PLATFORM_NAMES[status.platform_mode]
            )
        if self.path is not None:
            records = self.path.segments
            skipped = len(records) - status.segments
            if skipped in (0, 1) and 1 <= status.segment <= status.segments:
                kind = records[skipped + status.segment - 1][0]
                return {Cmd.MOVE_ABS: "点位到起点", Cmd.LINE_INTERP: "直线插补",
                        Cmd.ARC_INTERP: "圆弧插补"}[kind]
        return "等待切段"


def move_endpoint(st: ExtendedPlatformStatus, x: float, y: float, speed: int,
                  *, relative: bool = False) -> tuple[float, float]:
    """按本次发送前的 F1 和 STM32 单精度运算计算目标，03 报文仍发送原始增量。"""
    if not isinstance(relative, bool):
        raise ValueError("请明确选择绝对或相对运动")
    if type(speed) is not int or not 1 <= speed <= 100:
        raise ValueError("点位速度须为 1～100 mm/s 的整数")
    if not all(type(v) in (float, int) and -200 <= v <= 200 for v in (x, y)):
        raise ValueError("点位坐标或增量超出范围")
    if relative:
        if st is None or not st.ready:
            raise ValueError("相对运动需要平台停稳后的 F1 坐标")
        x, y = _f32(_f32(st.x) + _f32(x)), _f32(_f32(st.y) + _f32(y))
    if not (0 <= x <= 200 and 0 <= y <= 200):
        raise ValueError(f"目标 ({x:.3f}, {y:.3f}) mm 超出 0～200 mm 工作区")
    return _f32(x), _f32(y)


class ControlSession:
    """只使用本次连接发出的请求。跨重连保留各启动会话用过的最大任务号。"""

    def __init__(self):
        self._counter = secrets.randbits(32)
        self.task_numbers: dict[int, int] = {}
        self.reset()

    def reset(self):
        self.last: ControlStatus | None = None
        self.queries: dict[int, float] = {}
        self.invalidate()

    def invalidate(self):
        self.deadline = self.next_poll = 0.0
        self.queries.clear()

    def next_id(self) -> int:
        self._counter = (self._counter + 1) & 0xffffffff or 1
        return self._counter

    @property
    def status(self) -> ControlStatus | None:
        return self.last if time.monotonic() < self.deadline else None

    def next_task_id(self) -> int | None:
        st = self.status
        if st is None:
            return None
        last = max(st.task_id, self.task_numbers.get(st.session_id, 0))
        return last + 1 if last < 0xffffffff else None

    def poll_sent(self, request_id: int, now: float):
        self.queries = {k: t for k, t in self.queries.items() if now - t < FRESH_SECONDS}
        self.queries[request_id] = now
        self.next_poll = now + (0.1 if self.last else 0.35)

    def consume(self, info: ControlStatus, arrival: float, task_request: int | None) -> bool:
        """校验请求号、会话和递增序号，拒绝迟到或重复的 F3。"""
        if time.monotonic() - arrival >= FRESH_SECONDS:
            return False
        last = self.last
        if info.command == Cmd.QUERY_CONTROL:
            sent = self.queries.pop(info.request_id, None)
            if sent is None or arrival < sent or arrival - sent >= FRESH_SECONDS or info.result:
                return False
        elif (info.command != Cmd.SUBMIT_TASK or info.request_id != task_request
              or not last or info.session_id != last.session_id):
            return False

        if last and info.session_id == last.session_id:
            if not 0 < (info.sequence - last.sequence) % (1 << 32) < (1 << 31):
                return False
        else:
            self.queries.clear()
        self.last = info
        self.deadline = arrival + FRESH_SECONDS
        return True


def stationary(st: ExtendedPlatformStatus, *, allow_fault=False) -> bool:
    return (st.status in ((0, 255) if allow_fault else (0,))
            and st.vx == st.vy == 0 and not st.queue_used and not st.flags & 12)


def motion_block(command: int, st: ExtendedPlatformStatus, control: ControlStatus) -> str:
    """所有运动和设置共用准入条件。保留的旧版状态不能授权运动。"""
    if (control.platform_mode == F3_RESERVED_MODE or st.flags & F1_RESERVED_FLAG
            or st.status == PlatformStatus.FENCE_BLOCKED):
        return "设备报告旧版状态，请核实平台"
    if bool(st.flags & 8) != bool(st.queue_used) or st.flags & ~15:
        return "运动队列或标志异常"
    if control.task_state == 1:
        return "设备正在执行路径"
    if command == Cmd.CLEAR_ERROR:
        if control.platform_mode in (0, 7) and stationary(st, allow_fault=True):
            return ""
        return "清故障前请等待停稳"
    if (control.platform_mode == 7 or 3 in (control.x_mode, control.y_mode)
            or st.error or st.status == PlatformStatus.ERROR):
        return "请排查后清除故障"
    if command == Cmd.HOME or command in CONFIG:
        return "" if not control.platform_mode and stationary(st) else "请等待停稳且运动队列为空"
    if not st.homed:
        return "请先机械回零"
    if st.limit_mask or st.flags & 2:
        return "请检查限位"
    if command in TASK_COMMANDS:
        return "" if st.ready and control.platform_mode == 0 else "等待平台空闲且双轴停稳"
    return "未知的运动指令"
