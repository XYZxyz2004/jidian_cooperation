"""XY 工作台 J18 基础运动指令和 v2 编号路径任务。

帧格式（与 STM32 xusb.cpp 严格一致）：
    [0xAA] [CMD] [LEN] [DATA_0 .. DATA_{LEN-1}] [XOR_CHK] [0xFF]
    XOR_CHK = CMD ^ LEN ^ DATA_0 ^ ... ^ DATA_{LEN-1}
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from enum import IntEnum
from typing import List, Tuple

FRAME_HEADER = 0xAA
FRAME_TAIL = 0xFF
MAX_DATA_LEN = 59
# 旧控制功能退役后保留的状态值。仍可解码旧板反馈，但不能据此判定就绪。
F1_RESERVED_FLAG = 1 << 2
F3_RESERVED_MODE = 2


class CommandType(IntEnum):
    HOME = 0x01             # 回零：0B
    MOVE_ABS = 0x02         # 绝对运动：10B <ffH (x, y, speed_u16)
    MOVE_REL = 0x03         # 相对运动：10B <ffH (dx, dy, speed_u16)
    LINE_INTERP = 0x04      # 直线插补：18B <ffffH (x1, y1, x2, y2, speed_u16)
    ARC_INTERP = 0x05       # 圆弧插补：23B <fffffBH (xc, yc, r, a0, a1, cw, speed_u16)
    STOP = 0x06             # 紧急停止：0B
    QUERY_STATUS = 0x07     # 查询状态：0B -> 回复 0xF0
    # 0x08 已退役，后续命令编号不变。
    SET_SOFT_LIMIT = 0x09   # 软限位 <ffff 或 <BffffBffff
    SET_MOTION_CFG = 0x0A   # 运动参数 <fffbb
    CLEAR_ERROR = 0x0B      # 清除故障：0B（06 升级版固件支持）
    QUERY_EXT_STATUS = 0x0C # 查询扩展状态：0B -> 回复 0xF1
    QUERY_CONTROL = 0x0E    # 查询平台与最近受理任务 <I
    SUBMIT_TASK = 0x11      # 编号路径 <IIIH + 可选 02 起点定位 + 04/05 插补记录

    STATUS_RESPONSE = 0xF0  # 状态响应：10B <ffBB (x, y, status, error)
    EXT_STATUS_RESPONSE = 0xF1  # 06 扩展状态响应：22B
    ACK_RESPONSE = 0xF2     # 指令回执：2B <BB (acked_cmd, err_code)
    CONTROL_RESPONSE = 0xF3 # v2 平台与任务状态：27B


_CONTROL = struct.Struct("<BBIIII9B")
_TASK_IDS = struct.Struct("<III")
_XY_RECORD = struct.Struct("<Bff")
_ARC = struct.Struct("<BfffffB")
RESPONSE_LENGTHS = {
    CommandType.STATUS_RESPONSE: 10,
    CommandType.EXT_STATUS_RESPONSE: 22,
    CommandType.ACK_RESPONSE: 2,
    CommandType.CONTROL_RESPONSE: _CONTROL.size,
}


class PlatformStatus(IntEnum):
    IDLE = 0x00
    HOMING = 0x01
    INTERPING = 0x02
    MANUAL = 0x03
    FENCE_BLOCKED = 0x04
    ERROR = 0xFF


STATUS_LABELS: dict[int, str] = {
    int(PlatformStatus.IDLE): "空闲",
    int(PlatformStatus.HOMING): "回零中",
    int(PlatformStatus.INTERPING): "插补运行中",
    int(PlatformStatus.MANUAL): "点位运动中",
    int(PlatformStatus.FENCE_BLOCKED): "软限位拦截",
    int(PlatformStatus.ERROR): "故障锁定",
}

_COMMON_ERRORS: dict[int, str] = {
    0x00: "正常",
    0x01: "触发 X- 下限位",
    0x02: "触发 X+ 上限位",
    0x03: "触发 Y- 下限位",
    0x04: "触发 Y+ 上限位",
    0x05: "触发外边界软限位",
    0x06: "触发内部电子禁区",
    0x07: "旧版看门狗超时",
    0x08: "运动队列已满",
    0x09: "非法指令参数",
    0x0A: "USB 通信断开急停",
    0x0B: "平台忙或故障锁定",
    0x0C: "插补起点不符",
}

# 回零故障由 F0/F1 或回零指令的 F2 报告。F3 不接受这些码。
_HOME_REASONS = (
    "正负限位同时触发",
    "退出超程，负限位未释放",
    "快寻超程，未找到负限位",
    "退让超程，负限位未释放",
    "慢寻超程，未找到负限位",
    "工作零点负限位仍触发",
    "初始退出超时",
    "快寻超时",
    "退让超时",
    "慢寻超时",
    "工作零点偏移超时",
)
HOME_ERROR_LABELS = {
    base + offset: f"{axis}轴{reason}"
    for base, axis in ((0x20, "X"), (0x30, "Y"))
    for offset, reason in enumerate(_HOME_REASONS)
}
ERROR_LABELS = {**_COMMON_ERRORS, **HOME_ERROR_LABELS}

# 任务受理结果与后续执行状态分开判断。
TASK_ACK_LABELS = {
    **_COMMON_ERRORS,
    0x00: "已受理，请查看平台状态",
    0x05: "路径超出工作范围",
    0x06: "路径进入禁区",
    0x09: "路径参数或编号无效",
    0x0A: "USB 连接断开",
    0x0B: "未回零、平台忙、故障或限位",
}


@dataclass(frozen=True)
class ControlStatus:
    """F3 中 result 对应本次请求，任务字段始终描述最近一次已受理的任务。"""

    version: int
    command: int
    request_id: int
    session_id: int
    task_id: int
    sequence: int
    result: int
    task_state: int
    task_error: int
    segment: int
    segments: int
    platform_mode: int
    x_mode: int
    y_mode: int
    home_stages: int

    @property
    def home_x(self) -> int:
        return self.home_stages & 0x0F

    @property
    def home_y(self) -> int:
        return self.home_stages >> 4


@dataclass(frozen=True)
class PlatformStatusInfo:
    x: float
    y: float
    status: int
    error: int

    @property
    def status_text(self) -> str:
        return STATUS_LABELS.get(self.status, f"未知状态(0x{self.status:02X})")

    @property
    def error_text(self) -> str:
        return ERROR_LABELS.get(self.error, f"错误码 0x{self.error:02X}")


@dataclass(frozen=True)
class ExtendedPlatformStatus(PlatformStatusInfo):
    """An F1 snapshot includes the homing latch and the firmware's motion queue."""

    vx: float
    vy: float
    limit_mask: int
    flags: int
    queue_used: int
    queue_cap: int

    @property
    def homed(self) -> bool:
        return bool(self.flags & 1)

    @property
    def ready(self) -> bool:
        # Only the homed bit may be set. Block fence, reserved and queue flags,
        # even if other fields appear idle.
        return (
            self.status == PlatformStatus.IDLE
            and self.error == self.limit_mask == self.queue_used == 0
            and self.flags == 1
            and self.vx == self.vy == 0.0
        )

    @property
    def status_text(self) -> str:
        if self.status != PlatformStatus.IDLE:
            return super().status_text
        if not self.homed:
            return "未回零"
        if self.limit_mask:
            return "限位触发"
        return "可绘制" if self.ready else "未就绪"


def calc_checksum(cmd: int, data: bytes) -> int:
    chk = (cmd & 0xFF) ^ (len(data) & 0xFF)
    for b in data:
        chk ^= b
    return chk & 0xFF


def pack_frame(cmd: int, data: bytes = b"") -> bytes:
    if len(data) > MAX_DATA_LEN:
        raise ValueError(f"Payload too long: {len(data)}")
    chk = calc_checksum(cmd, data)
    return bytes([FRAME_HEADER, cmd & 0xFF, len(data) & 0xFF]) + data + bytes([chk, FRAME_TAIL])


def unpack_frame(frame: bytes) -> Tuple[int, bytes]:
    if len(frame) < 5:
        raise ValueError("Frame too short")
    if frame[0] != FRAME_HEADER or frame[-1] != FRAME_TAIL:
        raise ValueError("Invalid header or tail")
    cmd = frame[1]
    data_len = frame[2]
    if data_len > MAX_DATA_LEN:
        raise ValueError(f"Payload too long: {data_len}")
    if len(frame) != data_len + 5:
        raise ValueError(f"Frame length mismatch: expected {data_len + 5}, got {len(frame)}")
    data = frame[3 : 3 + data_len]
    chk = frame[3 + data_len]
    expected = calc_checksum(cmd, data)
    if chk != expected:
        raise ValueError(f"Checksum mismatch: 0x{chk:02X} != 0x{expected:02X}")
    return cmd, data


def _integer(value: int) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _check_ids(*values: int) -> None:
    if not all(_integer(value) and 1 <= value <= 0xFFFFFFFF for value in values):
        raise ValueError("会话、请求和任务编号须为非零 32 位无符号整数")


def _check_range(label: str, low: float, high: float, *values: float) -> None:
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool)
               and low <= v <= high for v in values):
        raise ValueError(f"{label}须在 {low}～{high} 之间")


def _check_bounds(x0: float, x1: float, y0: float, y1: float) -> None:
    _check_range("限位或禁区坐标 (mm)", 0, 200, x0, x1, y0, y1)
    # 检查写入设备后的精度，避免两个相邻输入被舍入为同一个边界。
    x0, x1, y0, y1 = struct.unpack("<4f", struct.pack("<4f", x0, x1, y0, y1))
    if x0 >= x1 or y0 >= y1:
        raise ValueError("X、Y 下限均须小于上限")


def _f32(value: float) -> float:
    """Validate coordinates and arc sweeps at the precision seen by the STM32."""
    try:
        number = struct.unpack("<f", struct.pack("<f", value))[0]
    except (OverflowError, struct.error) as exc:
        raise ValueError("路径参数超出单精度范围") from exc
    if not math.isfinite(number) or isinstance(value, bool):
        raise ValueError("路径参数须为有限数值")
    return number


def _snap_arc_boundary(value: float) -> float:
    # Only correct double-precision trigonometric roundoff at the travel limits.
    if abs(value) <= 1e-10:
        return 0.0
    if abs(value - 200.0) <= 1e-10:
        return 200.0
    return value


def _project_arc_point(xc: float, yc: float, r: float, degrees: float) -> tuple[float, float]:
    degrees %= 360.0
    # Use exact quadrant points at tangencies to the edge of the workspace.
    if degrees % 90 == 0:
        u, v = ((1, 0), (0, 1), (-1, 0), (0, -1))[int(degrees / 90) % 4]
    else:
        theta = math.radians(degrees)
        u, v = math.cos(theta), math.sin(theta)
    x = _snap_arc_boundary(xc + r * u)
    y = _snap_arc_boundary(yc + r * v)
    return x, y


def arc_position_mm(xc: float, yc: float, r: float, degrees: float) -> tuple[float, float]:
    """Preview at the same input and output precision as the positioning record."""
    x, y = _project_arc_point(_f32(xc), _f32(yc), _f32(r), _f32(degrees))
    return _f32(x), _f32(y)


def _arc_point(xc: float, yc: float, r: float, degrees: float) -> tuple[float, float]:
    x, y = _project_arc_point(xc, yc, r, degrees)
    _check_range("圆弧坐标 (mm)", 0, 200, x, y)
    return _f32(x), _f32(y)


def _arc_geometry(xc, yc, r, a0, a1, cw):
    if not isinstance(cw, bool):
        raise ValueError("顺时针标志须为布尔值")
    _check_range("圆弧角度 (°)", -360, 360, a0, a1)
    if abs(a1 - a0) > 360:
        raise ValueError("起止角之差不能超过 360°")
    xc, yc, r = _f32(xc), _f32(yc), _f32(r)
    if r <= _f32(0.05):
        raise ValueError("半径须大于 0.05 mm")
    full = abs(a1 - a0) in (0, 360)
    a0, a1 = _f32(a0), _f32(a1)
    difference = _f32(a0 - a1 if cw else a1 - a0)
    if abs(difference) > 360 or (abs(difference) in (0, 360)) != full:
        raise ValueError("角度在单精度下失真，请重新设置起止角")
    start = _arc_point(xc, yc, r, a0)
    end = start if full else _arc_point(xc, yc, r, a1)
    # Only extrema on the directed arc matter. An unused part of the circle
    # may lie outside the travel limits.
    for angle in (0, 90, 180, 270):
        distance = (a0 - angle if cw else angle - a0) % 360
        if full or distance <= difference % 360:
            _arc_point(xc, yc, r, angle)
    return (CommandType.ARC_INTERP, xc, yc, r, a0, a1, cw), start, end


@dataclass(frozen=True)
class MotionPath:
    """一个速度、一条编号任务。可先绝对定位，再执行一段或多段插补。"""

    speed: int
    segments: tuple[tuple, ...]
    endpoint: tuple[float, float] = field(init=False)
    _payload: bytes = field(init=False, repr=False)

    def __post_init__(self):
        if not _integer(self.speed) or not 1 <= self.speed <= 100:
            raise ValueError("任务速度须为 1～100 mm/s 的整数")
        if not isinstance(self.segments, (tuple, list)) or not 1 <= len(self.segments) <= 5:
            raise ValueError("路径须包含 1～5 段")
        records = []
        data = bytearray(struct.pack("<H", self.speed))
        point = None
        for index, segment in enumerate(self.segments):
            if not isinstance(segment, (tuple, list)) or not segment or not _integer(segment[0]):
                raise ValueError("路径段格式无效")
            kind = segment[0]
            if kind == CommandType.MOVE_ABS and (index != 0 or len(self.segments) == 1):
                raise ValueError("起点定位只能作为首段，且后续须有插补段")
            if kind in (CommandType.MOVE_ABS, CommandType.LINE_INTERP) and len(segment) == 3:
                label = "定位起点" if kind == CommandType.MOVE_ABS else "直线终点"
                _check_range(f"{label} (mm)", 0, 200, *segment[1:])
                point = (_f32(segment[1]), _f32(segment[2]))
                record = (CommandType(kind), *point)
                data.extend(_XY_RECORD.pack(*record))
            elif kind == CommandType.ARC_INTERP and len(segment) == 7:
                record, start, end = _arc_geometry(*segment[1:])
                # 旧式纯插补可以从圆弧起步，由固件核对实时位置与首弧起点。
                if point is not None and any(abs(a - b) > 0.0005 for a, b in zip(point, start)):
                    raise ValueError("圆弧起点须与上一段终点重合")
                point = end
                data.extend(_ARC.pack(*record))
            else:
                raise ValueError("路径记录仅允许起点定位、直线插补或圆弧插补")
            records.append(record)
        if _TASK_IDS.size + len(data) > MAX_DATA_LEN:
            raise ValueError("路径记录超出单帧载荷上限")
        object.__setattr__(self, "segments", tuple(records))
        object.__setattr__(self, "endpoint", point)
        object.__setattr__(self, "_payload", bytes(data))

    @classmethod
    def polyline(cls, points, speed: int) -> MotionPath:
        try:
            segments = tuple(
                (CommandType.MOVE_ABS if i == 0 else CommandType.LINE_INTERP, x, y)
                for i, (x, y) in enumerate(points)
            )
        except (TypeError, ValueError) as exc:
            raise ValueError("折线点须为 (X, Y) 坐标对") from exc
        return cls(speed, segments)

    @classmethod
    def line(cls, x1, y1, x2, y2, speed: int) -> MotionPath:
        return cls.polyline(((x1, y1), (x2, y2)), speed)

    @classmethod
    def arc(cls, xc, yc, r, a0, a1, cw: bool, speed: int) -> MotionPath:
        start = _arc_point(_f32(xc), _f32(yc), _f32(r), _f32(a0))
        arc = (CommandType.ARC_INTERP, xc, yc, r, a0, a1, cw)
        return cls(speed, ((CommandType.MOVE_ABS, *start), arc))

    def payload(self) -> bytes:
        """Return speed and records only. IDs are assigned at dispatch."""
        return self._payload


class CommandBuilder:
    """04 / 06 基础运动指令及 06 固件扩展指令。"""

    @staticmethod
    def home() -> bytes:
        return pack_frame(CommandType.HOME)

    @staticmethod
    def stop() -> bytes:
        return pack_frame(CommandType.STOP)

    @staticmethod
    def clear_error() -> bytes:
        return pack_frame(CommandType.CLEAR_ERROR)

    @staticmethod
    def query_status() -> bytes:
        return pack_frame(CommandType.QUERY_STATUS)

    @staticmethod
    def query_ext_status() -> bytes:
        return pack_frame(CommandType.QUERY_EXT_STATUS)

    @staticmethod
    def query_control(request_id: int) -> bytes:
        _check_ids(request_id)
        return pack_frame(CommandType.QUERY_CONTROL, struct.pack("<I", request_id))

    @staticmethod
    def submit_task(
        session_id: int, request_id: int, task_id: int, path: MotionPath
    ) -> bytes:
        _check_ids(session_id, request_id, task_id)
        if not isinstance(path, MotionPath):
            raise ValueError("请提交有效的直线或圆弧路径")
        payload = _TASK_IDS.pack(session_id, request_id, task_id) + path.payload()
        return pack_frame(CommandType.SUBMIT_TASK, payload)

    @staticmethod
    def set_outer_limit(min_x: float, max_x: float, min_y: float, max_y: float) -> bytes:
        """只更新并启用外框，保留板端禁区。"""
        _check_bounds(min_x, max_x, min_y, max_y)
        return pack_frame(CommandType.SET_SOFT_LIMIT, struct.pack("<4f", min_x, max_x, min_y, max_y))

    @staticmethod
    def set_soft_limit(
        min_x: float, max_x: float, min_y: float, max_y: float, *,
        outer_enabled: bool = True, keepout: tuple[float, float, float, float] | None = None,
    ) -> bytes:
        """同时设置外框和禁区。禁区按 (X0, Y0, X1, Y1) 传入，None 表示关闭。"""
        if not isinstance(outer_enabled, bool):
            raise ValueError("外框使能须为布尔值")
        _check_bounds(min_x, max_x, min_y, max_y)
        if keepout is not None:
            if not isinstance(keepout, (tuple, list)) or len(keepout) != 4:
                raise ValueError("禁区坐标须为 (X0, Y0, X1, Y1)")
            x0, y0, x1, y1 = keepout
            _check_bounds(x0, x1, y0, y1)
        payload = struct.pack(
            "<B4fB4f", outer_enabled, min_x, max_x, min_y, max_y,
            keepout is not None, *(keepout or (0, 0, 0, 0)),
        )
        return pack_frame(CommandType.SET_SOFT_LIMIT, payload)

    @staticmethod
    def set_motion_cfg(
        max_vel: float, acc: float, inter_step: float, x_dir: int, y_dir: int
    ) -> bytes:
        _check_range("最大速度 (mm/s)", 1, 100, max_vel)
        _check_range("加速度 (mm/s²)", 10, 5000, acc)
        _check_range("插补步长 (mm)", 0.02, 2, inter_step)
        if not all(_integer(v) and v in (-1, 1) for v in (x_dir, y_dir)):
            raise ValueError("轴方向须为 +1 或 -1")
        payload = struct.pack("<fffbb", max_vel, acc, inter_step, x_dir, y_dir)
        return pack_frame(CommandType.SET_MOTION_CFG, payload)

    @staticmethod
    def move_abs(x: float, y: float, speed: int) -> bytes:
        spd = max(1, min(65535, int(round(speed))))
        return pack_frame(CommandType.MOVE_ABS, struct.pack("<ffH", float(x), float(y), spd))

    @staticmethod
    def move_rel(dx: float, dy: float, speed: int) -> bytes:
        spd = max(1, min(65535, int(round(speed))))
        return pack_frame(CommandType.MOVE_REL, struct.pack("<ffH", float(dx), float(dy), spd))

    @staticmethod
    def line_interp(x1: float, y1: float, x2: float, y2: float, speed: int) -> bytes:
        spd = max(1, min(65535, int(round(speed))))
        payload = struct.pack("<ffffH", float(x1), float(y1), float(x2), float(y2), spd)
        return pack_frame(CommandType.LINE_INTERP, payload)

    @staticmethod
    def arc_interp(
        xc: float,
        yc: float,
        radius: float,
        angle_start: float,
        angle_end: float,
        clockwise: bool,
        speed: int,
    ) -> bytes:
        spd = max(1, min(65535, int(round(speed))))
        payload = struct.pack(
            "<fffffBH",
            float(xc),
            float(yc),
            float(radius),
            float(angle_start),
            float(angle_end),
            1 if clockwise else 0,
            spd,
        )
        return pack_frame(CommandType.ARC_INTERP, payload)


class FrameStreamParser:
    """带噪声滑窗重同步的二进制帧解析器。"""

    def __init__(self, max_buffer: int = 2048, *, responses_only: bool = False) -> None:
        self._buf = bytearray()
        self._max_buffer = max_buffer
        self._responses_only = responses_only

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes) -> List[Tuple[int, bytes, bytes]]:
        """喂入串口字节流，返回 [(cmd, payload, raw_frame), ...]。"""
        if not chunk:
            return []
        self._buf.extend(chunk)
        out: List[Tuple[int, bytes, bytes]] = []
        buf = self._buf

        while len(buf) >= 5:
            if buf[0] != FRAME_HEADER:
                idx = buf.find(FRAME_HEADER)
                if idx < 0:
                    buf.clear()
                    break
                del buf[:idx]
                if len(buf) < 5:
                    break

            data_len = buf[2]
            # USB replies have fixed sizes. A corrupt LEN (e.g. AA F2 30)
            # must not swallow a following ACK while waiting for 53 bytes.
            if data_len > MAX_DATA_LEN or (
                self._responses_only and RESPONSE_LENGTHS.get(buf[1]) != data_len
            ):
                del buf[0]
                continue

            frame_len = data_len + 5
            if len(buf) < frame_len:
                break

            if buf[frame_len - 1] != FRAME_TAIL:
                del buf[0]
                continue

            raw = bytes(buf[:frame_len])
            cmd = raw[1]
            payload = raw[3 : 3 + data_len]
            if raw[3 + data_len] != calc_checksum(cmd, payload):
                del buf[0]
                continue

            del buf[:frame_len]
            out.append((cmd, payload, raw))

        if len(buf) > self._max_buffer:
            buf.clear()
        return out


def parse_status_payload(data: bytes) -> PlatformStatusInfo:
    if len(data) != 10:
        raise ValueError(f"Invalid 0xF0 status length: {len(data)}")
    x, y, status, error = struct.unpack("<ffBB", data)
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("平台返回的 XY 坐标无效")
    return PlatformStatusInfo(x=x, y=y, status=status, error=error)


def parse_ext_status_payload(data: bytes) -> ExtendedPlatformStatus:
    if len(data) != RESPONSE_LENGTHS[CommandType.EXT_STATUS_RESPONSE]:
        raise ValueError(f"Invalid 0xF1 status length: {len(data)}")
    x, y, vx, vy, status, error, limits, flags, used, cap = struct.unpack("<ffff6B", data)
    if not all(map(math.isfinite, (x, y, vx, vy))):
        raise ValueError("扩展状态中的坐标或速度无效")
    if not cap or used > cap:
        raise ValueError("扩展状态中的运动队列长度无效")
    return ExtendedPlatformStatus(x, y, status, error, vx, vy, limits, flags, used, cap)


def parse_ack_payload(data: bytes) -> Tuple[int, int]:
    if len(data) != 2:
        raise ValueError(f"Invalid 0xF2 ack length: {len(data)}")
    return int(data[0]), int(data[1])


def parse_control_payload(data: bytes) -> ControlStatus:
    if len(data) != _CONTROL.size:
        raise ValueError(f"Invalid 0xF3 control length: {len(data)}")
    st = ControlStatus(*_CONTROL.unpack(data))
    if st.version != 2 or st.command not in (CommandType.QUERY_CONTROL, CommandType.SUBMIT_TASK):
        raise ValueError("平台状态版本或原命令无效")
    _check_ids(st.session_id, st.request_id)
    if (st.platform_mode > 7 or st.x_mode > 3 or st.y_mode > 3
            or st.home_x > 6 or st.home_y > 6):
        raise ValueError("平台或轴状态无效")
    if st.result not in _COMMON_ERRORS or st.task_error not in _COMMON_ERRORS:
        raise ValueError("控制请求或任务结果码无效")
    if st.task_state == 0:
        if st.task_id or st.task_error or st.segment or st.segments:
            raise ValueError("无任务状态携带了非零任务字段")
    elif (st.task_state > 4 or not st.task_id or not 1 <= st.segment <= st.segments <= 5
          or (st.task_state in (1, 2) and st.task_error)
          or (st.task_state == 2 and st.segment != st.segments)):
        raise ValueError("任务状态与任务号、结果或进度不一致")
    return st
