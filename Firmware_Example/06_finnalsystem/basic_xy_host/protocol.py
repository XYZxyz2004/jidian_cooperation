"""XY 工作台基础控制通信协议编解码模块（兼容 04 原版与 06 升级版 STM32 固件）。

帧格式（与 STM32 xusb.cpp 严格一致）：
    [0xAA] [CMD] [LEN] [DATA_0 .. DATA_{LEN-1}] [XOR_CHK] [0xFF]
    XOR_CHK = CMD ^ LEN ^ DATA_0 ^ ... ^ DATA_{LEN-1}
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import List, Tuple

FRAME_HEADER = 0xAA
FRAME_TAIL = 0xFF
MAX_DATA_LEN = 48


class CommandType(IntEnum):
    HOME = 0x01             # 回零：0B
    MOVE_ABS = 0x02         # 绝对运动：10B <ffH (x, y, speed_u16)
    MOVE_REL = 0x03         # 相对运动：10B <ffH (dx, dy, speed_u16)
    LINE_INTERP = 0x04      # 直线插补：18B <ffffH (x1, y1, x2, y2, speed_u16)
    ARC_INTERP = 0x05       # 圆弧插补：23B <fffffBH (xc, yc, r, a0, a1, cw, speed_u16)
    STOP = 0x06             # 紧急停止：0B
    QUERY_STATUS = 0x07     # 查询状态：0B -> 回复 0xF0
    CLEAR_ERROR = 0x0B      # 清除故障：0B（06 升级版固件支持）

    STATUS_RESPONSE = 0xF0  # 状态响应：10B <ffBB (x, y, status, error)
    ACK_RESPONSE = 0xF2     # 指令回执：2B <BB (acked_cmd, err_code)


class PlatformStatus(IntEnum):
    IDLE = 0x00
    HOMING = 0x01
    INTERPING = 0x02
    MANUAL = 0x03
    FENCE_BLOCKED = 0x04
    ERROR = 0xFF


STATUS_LABELS: dict[int, str] = {
    int(PlatformStatus.IDLE): "空闲就绪",
    int(PlatformStatus.HOMING): "回零中",
    int(PlatformStatus.INTERPING): "插补运行中",
    int(PlatformStatus.MANUAL): "点位运动中",
    int(PlatformStatus.FENCE_BLOCKED): "软限位拦截",
    int(PlatformStatus.ERROR): "故障锁定",
}

ERROR_LABELS: dict[int, str] = {
    0x00: "正常",
    0x01: "触发 X- 下限位",
    0x02: "触发 X+ 上限位",
    0x03: "触发 Y- 下限位",
    0x04: "触发 Y+ 上限位",
    0x05: "触发外边界软限位",
    0x06: "触发内部电子禁区",
    0x07: "速度流看门狗超时",
    0x08: "运动队列已满",
    0x09: "非法指令参数",
    0x0A: "USB 通信断开急停",
    0x0B: "故障态拒收指令",
}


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
    if len(frame) != data_len + 5:
        raise ValueError(f"Frame length mismatch: expected {data_len + 5}, got {len(frame)}")
    data = frame[3 : 3 + data_len]
    chk = frame[3 + data_len]
    expected = calc_checksum(cmd, data)
    if chk != expected:
        raise ValueError(f"Checksum mismatch: 0x{chk:02X} != 0x{expected:02X}")
    return cmd, data


class CommandBuilder:
    """基础运动指令打包器（与 04 / 06 固件完全兼容）。"""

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

    def __init__(self, max_buffer: int = 2048) -> None:
        self._buf = bytearray()
        self._max_buffer = max_buffer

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
            if data_len > MAX_DATA_LEN:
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
    if len(data) < 10:
        raise ValueError(f"Invalid 0xF0 status length: {len(data)}")
    x, y, status, error = struct.unpack("<ffBB", data[:10])
    return PlatformStatusInfo(x=x, y=y, status=status, error=error)


def parse_ack_payload(data: bytes) -> Tuple[int, int]:
    if len(data) < 2:
        raise ValueError(f"Invalid 0xF2 ack length: {len(data)}")
    return int(data[0]), int(data[1])
