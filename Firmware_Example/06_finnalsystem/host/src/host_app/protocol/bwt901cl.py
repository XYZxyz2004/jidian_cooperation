"""维特智能 BWT901CL 九轴姿态传感器协议编解码与姿态代数模块。

参数严格依据维特智能官方语雀文档（https://wit-motion.yuque.com/wumwnr/docs/syg9sx）：
1. 固定 11 字节定长帧：`0x55 | TYPE | DATA0..DATA7 (4x int16 LE) | SUMCRC`
   `SUMCRC = sum(frame[0:10]) & 0xFF`
2. 数据包换算公式：
   - 0x50 时间包：YY, MM, DD, HH, MN, SS, ms=(MSH<<8)|MSL
   - 0x51 加速度：Ax, Ay, Az = raw / 32768 * 16 (g)，Temp = raw / 100 (℃)
   - 0x52 角速度：Wx, Wy, Wz = raw / 32768 * 2000 (°/s)，Voltage = raw / 100 (V，蓝牙产品电池电压)
   - 0x53 姿态角：Roll(X), Pitch(Y), Yaw(Z) = raw / 32768 * 180 (°)，Version = uint16((VH<<8)|VL)
   - 0x54 磁场包：内置 QMC5883P (±2 Gauss = ±200 uT，6.67 nT/LSB)，B(uT) = raw / 150.0，Temp = raw / 100 (℃)
   - 0x59 四元数：q0(w), q1(x), q2(y), q3(z) = raw / 32768.0
   - 0x5F 寄存器读应答：连续 4 个 16 位寄存器值
3. 写配置指令流程：
   - 解锁：`FF AA 69 88 B5`（10 秒内有效）
   - 写寄存器：`FF AA <ADDR> <DATAL> <DATAH>`
   - 保存：`FF AA 00 00 00`
   - 注：官方手册明确 Z 轴硬件置零 `FF AA 01 04 00` 仅在 6 轴算法(AXIS6=1)下生效；
     9 轴磁场融合模式下为绝对航向角，因此本模块同时提供基于四元数共轭的【上位机软件全姿态零位校准】。
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from typing import Callable, Iterable, Optional

FRAME_HEADER = 0x55
FRAME_LENGTH = 11
FRAME_LENGTH_20B = 20

VALID_PACKET_TYPES = frozenset({
    0x50, 0x51, 0x52, 0x53, 0x54, 0x55,
    0x56, 0x57, 0x58, 0x59, 0x5A, 0x5F,
})
VALID_20B_TYPES = frozenset({0x61, 0x71})

ACC_SCALE_G = 16.0 / 32768.0
GYRO_SCALE_DPS = 2000.0 / 32768.0
ANGLE_SCALE_DEG = 180.0 / 32768.0
MAG_SCALE_UT = 1.0 / 150.0        # QMC5883P: 6.67 nT/LSB ≈ 1/150 uT/LSB (±200 uT)
QUAT_SCALE = 1.0 / 32768.0


# ---------------------------------------------------------------------------
# 官方 5 字节寄存器指令常量与事务序列
# ---------------------------------------------------------------------------
CMD_UNLOCK = bytes([0xFF, 0xAA, 0x69, 0x88, 0xB5])
CMD_SAVE = bytes([0xFF, 0xAA, 0x00, 0x00, 0x00])
CMD_REBOOT = bytes([0xFF, 0xAA, 0x00, 0xFF, 0x00])
CMD_FACTORY_RESET = bytes([0xFF, 0xAA, 0x00, 0x01, 0x00])

CMD_CAL_NORMAL = bytes([0xFF, 0xAA, 0x01, 0x00, 0x00])
CMD_CAL_ACCEL = bytes([0xFF, 0xAA, 0x01, 0x01, 0x00])
CMD_ZERO_YAW_6AXIS = bytes([0xFF, 0xAA, 0x01, 0x04, 0x00])
CMD_CAL_MAG_SPHERE = bytes([0xFF, 0xAA, 0x01, 0x07, 0x00])
CMD_XY_ANGLE_REF = bytes([0xFF, 0xAA, 0x01, 0x08, 0x00])

CMD_ALG_9AXIS = bytes([0xFF, 0xAA, 0x24, 0x00, 0x00])
CMD_ALG_6AXIS = bytes([0xFF, 0xAA, 0x24, 0x01, 0x00])

# RSW(0x02): 开启 ACC(bit1)+GYRO(bit2)+ANGLE(bit3)+MAG(bit4)+QUAT(bit9) = 0x021E
CMD_RSW_FULL_9AXIS = bytes([0xFF, 0xAA, 0x02, 0x1E, 0x02])
# RRATE(0x03): 0x06=10Hz, 0x08=50Hz, 0x09=100Hz, 0x0B=200Hz
CMD_RRATE_100HZ = bytes([0xFF, 0xAA, 0x03, 0x09, 0x00])

# 官方寄存器地址与配置选项表（供硬件配置选项卡按 写寄存器 / 读寄存器 分类展示）
REG_SAVE = 0x00
REG_CALSW = 0x01
REG_RSW = 0x02
REG_RRATE = 0x03
REG_BAUD = 0x04
REG_AXOFFSET = 0x05
REG_GXOFFSET = 0x08
REG_HXOFFSET = 0x0B
REG_HXR = 0x1C
REG_BANDWIDTH = 0x1F
REG_ORIENT = 0x23
REG_AXIS6 = 0x24
REG_VERSION = 0x2E
REG_GYROCAL = 0x63
REG_BATTERY = 0x64

REGISTER_NAME_MAP: dict[int, str] = {
    0x00: "SAVE(保存/重启/出厂)",
    0x01: "CALSW(校准模式)",
    0x02: "RSW(输出内容掩码)",
    0x03: "RRATE(回传速率)",
    0x04: "BAUD(串口波特率)",
    0x05: "AXOFFSET(X加计零偏)",
    0x06: "AYOFFSET(Y加计零偏)",
    0x07: "AZOFFSET(Z加计零偏)",
    0x08: "GXOFFSET(X陀螺零偏)",
    0x09: "GYOFFSET(Y陀螺零偏)",
    0x0A: "GZOFFSET(Z陀螺零偏)",
    0x0B: "HXOFFSET(X磁场零偏)",
    0x0C: "HYOFFSET(Y磁场零偏)",
    0x0D: "HZOFFSET(Z磁场零偏)",
    0x1C: "HXR(X磁场半径)",
    0x1D: "HYR(Y磁场半径)",
    0x1E: "HZR(Z磁场半径)",
    0x1F: "BANDWIDTH(滤波带宽)",
    0x23: "ORIENT(安装方向)",
    0x24: "AXIS6(6/9轴算法)",
    0x2E: "VERSION(固件版本)",
    0x3A: "HX(实时X磁场)",
    0x3B: "HY(实时Y磁场)",
    0x3C: "HZ(实时Z磁场)",
    0x40: "TEMP(模块温度)",
    0x63: "GYROCAL(陀螺自校)",
    0x64: "BATTERY(电池电量)",
}

RRATE_OPTIONS: list[tuple[str, int]] = [
    ("0.2 Hz", 0x01),
    ("0.5 Hz", 0x02),
    ("1 Hz", 0x03),
    ("2 Hz", 0x04),
    ("5 Hz", 0x05),
    ("10 Hz (出厂默认)", 0x06),
    ("20 Hz", 0x07),
    ("50 Hz", 0x08),
    ("100 Hz (推荐)", 0x09),
    ("200 Hz (高速)", 0x0B),
]

BANDWIDTH_OPTIONS: list[tuple[str, int]] = [
    ("256 Hz (无滤波)", 0x00),
    ("188 Hz", 0x01),
    ("98 Hz", 0x02),
    ("42 Hz", 0x03),
    ("20 Hz (推荐默认)", 0x04),
    ("10 Hz", 0x05),
    ("5 Hz (强抗振滤波)", 0x06),
]

ORIENT_OPTIONS: list[tuple[str, int]] = [
    ("水平安装 (0x00)", 0x00),
    ("垂直安装 (0x01)", 0x01),
]

ALG_OPTIONS: list[tuple[str, int]] = [
    ("6轴算法 (推荐防Yaw漂移)", 0x01),
    ("9轴地磁融合 (需磁校准)", 0x00),
]

GYROCAL_OPTIONS: list[tuple[str, int]] = [
    ("开启自动校准 (0x00)", 0x00),
    ("关闭自动校准 (0x01)", 0x01),
]

RSW_BIT_OPTIONS: list[tuple[str, int]] = [
    ("时间 (0x50)", 0),
    ("加速度 (0x51)", 1),
    ("角速度 (0x52)", 2),
    ("姿态角 (0x53)", 3),
    ("磁场 (0x54)", 4),
    ("四元数 (0x59)", 9),
]


def build_write_reg(addr: int, value: int) -> bytes:
    """构建 5 字节写寄存器指令：0xFF 0xAA ADDR VAL_L VAL_H。"""
    return struct.pack("<BBBH", 0xFF, 0xAA, addr & 0xFF, value & 0xFFFF)


def build_read_reg(start_addr: int) -> bytes:
    """构建 5 字节读寄存器请求（无需解锁，模块返回 0x5F 帧含连续 4 个寄存器）。"""
    return bytes([0xFF, 0xAA, 0x27, start_addr & 0xFF, 0x00])


def axis_count_from_reply(ptype: int, values: tuple[int, ...]) -> int | None:
    """仅在等待 AXIS6 查询时使用。标准 0x5F 回包没有寄存器地址。"""
    if ptype == 0x5F and len(values) == 4:
        value = values[0]
    elif ptype == 0x71 and len(values) == 9 and values[0] == REG_AXIS6:
        value = values[1]
    else:
        return None
    return {0: 9, 1: 6}.get(value)


def build_config_transaction(commands: Iterable[tuple[bytes, float]]) -> list[tuple[bytes, float]]:
    """包装标准『解锁 -> 指令序列 -> 保存』事务，每项为 (指令字节, 发送后等待秒数)。"""
    seq: list[tuple[bytes, float]] = [(CMD_UNLOCK, 0.20)]
    seq.extend(commands)
    seq.append((CMD_SAVE, 0.15))
    return seq


def build_unlock_transaction(commands: Iterable[tuple[bytes, float]]) -> list[tuple[bytes, float]]:
    """包装『解锁 -> 指令序列（暂不保存）』事务，用于进入交互式磁力计三维球面校准。"""
    seq: list[tuple[bytes, float]] = [(CMD_UNLOCK, 0.20)]
    seq.extend(commands)
    return seq


# ---------------------------------------------------------------------------
# 数据结构与四元数运算（Z-Y-X 内旋：Yaw -> Pitch -> Roll）
# ---------------------------------------------------------------------------
def calc_checksum(frame_head10: bytes) -> int:
    return sum(frame_head10) & 0xFF


def build_wit_packet(ptype: int, values_4xi16: tuple[int, int, int, int]) -> bytes:
    """按维特 11 字节协议打包一帧（用于仿真器与单元测试闭环验证）。"""
    clamped = [max(-32768, min(32767, int(v))) for v in values_4xi16]
    head10 = struct.pack("<BB4h", FRAME_HEADER, ptype & 0xFF, *clamped)
    return head10 + bytes([calc_checksum(head10)])


def build_wit_20b_packet(values_9xi16: tuple[int, ...]) -> bytes:
    """按维特 20 字节合并协议 (0x55 0x61) 打包一帧：Acc(3)+Gyro(3)+Angle(3)，无校验字节。"""
    clamped = [max(-32768, min(32767, int(v))) for v in values_9xi16[:9]]
    return struct.pack("<BB9h", FRAME_HEADER, 0x61, *clamped)


def euler_zyx_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    """Z-Y-X 内旋欧拉角（度）转单位四元数 (w, x, y, z)。"""
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    yv = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return quat_normalize((w, x, yv, z))


def quat_to_euler_zyx(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """单位四元数 (w, x, y, z) 转 Z-Y-X 内旋欧拉角 (roll, pitch, yaw)，单位度。"""
    w, x, y, z = quat_normalize(q)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.degrees(math.asin(sinp))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))
    return roll, pitch, yaw


def quat_normalize(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if n < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def quat_conjugate(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    return (q[0], -q[1], -q[2], -q[3])


def quat_multiply(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_rotate_vec(
    q: tuple[float, float, float, float],
    v: tuple[float, float, float],
) -> tuple[float, float, float]:
    """使用四元数旋转三维向量 v' = q * v * q*。"""
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def wrap_angle_deg(angle: float) -> float:
    """将角度归一化至 [-180°, +180°)。"""
    return (angle + 180.0) % 360.0 - 180.0


@dataclass
class ImuSample:
    """单时刻完整传感器姿态快照（包含原始姿态与经软件零位校准后的相对姿态）。"""

    t: float = 0.0
    # 软件零位校准后的工作姿态角（供控制模式与 UI 主显示使用）
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    # 传感器硬件上报原始姿态角
    raw_roll: float = 0.0
    raw_pitch: float = 0.0
    raw_yaw: float = 0.0
    # 三轴加速度 (g)
    ax: float = 0.0
    ay: float = 0.0
    az: float = 1.0
    # 三轴角速度 (°/s)
    gx: float = 0.0
    gy: float = 0.0
    gz: float = 0.0
    # 三轴磁场 (uT)
    mx: float = 0.0
    my: float = 0.0
    mz: float = 0.0
    # 校准后单位四元数 (w, x, y, z)
    q0: float = 1.0
    q1: float = 0.0
    q2: float = 0.0
    q3: float = 0.0
    # 辅助状态量
    temp_c: float = 25.0
    battery_v: float = 3.70
    firmware_ver: int = 0
    has_quat_frame: bool = False
    has_mag_frame: bool = False

    @property
    def quat(self) -> tuple[float, float, float, float]:
        return (self.q0, self.q1, self.q2, self.q3)


@dataclass
class ParserDiagnostics:
    bytes_received: int = 0
    valid_frames: int = 0
    checksum_errors: int = 0
    resync_bytes: int = 0
    quat_norm_error: float = 0.0


class Bwt901clFrameParser:
    """字节流滑动窗口增量解帧器（自动兼容 11 字节 BT2.0 协议与 20 字节 BLE5.0 0x55 0x61/0x71 协议）。

    特性：
    - 自动识别并解析：
      1) 经典 11 字节协议：`0x55 | 0x50..0x5F | 4x int16 | SUMCRC`
      2) 维特 20 字节合并协议（BWT901BLECL / WT901BLECL）：
         - `0x55 0x61 | ax,ay,az,wx,wy,wz,roll,pitch,yaw (9x int16)`（20 字节，无校验和）
         - `0x55 0x71 | reg_start(u16) | 8x int16`（20 字节寄存器读应答）
    - 支持蓝牙 SPP / USB CH340 串口任意粘包、半包拆分与启动噪声帧头锁定；
    - 缓冲区防溢出保护（>8192 字节无有效帧自动清理）。
    """

    def __init__(self, max_buffer: int = 8192) -> None:
        self._buf = bytearray()
        self._max_buffer = max_buffer
        self.diag = ParserDiagnostics()
        self.last_registers: tuple[int, ...] | None = None
        self.protocol_mode: str = "unknown"  # "unknown" | "11B_BT2" | "20B_BLE5"
        self._locked_20b: bool = False

    def reset(self) -> None:
        self._buf.clear()
        self._locked_20b = False

    def feed(
        self,
        chunk: bytes,
        *,
        on_resync: Callable[[int], None] | None = None,
        pending_register: int | None = None,
    ) -> list[tuple[int, tuple[int, ...]]]:
        """可选回调报告丢字节前已解析的包数，用于分隔同一次读取中的采样。"""
        if not chunk:
            return []
        self.diag.bytes_received += len(chunk)
        self._buf.extend(chunk)
        buf = self._buf
        packets: list[tuple[int, tuple[int, ...]]] = []

        def skip(count: int, *, checksum_error: bool = False) -> None:
            if on_resync is not None:
                on_resync(len(packets))
            if checksum_error:
                self.diag.checksum_errors += 1
            else:
                self.diag.resync_bytes += count
            del buf[:count]

        while len(buf) >= FRAME_LENGTH:
            if buf[0] != FRAME_HEADER:
                idx = buf.find(FRAME_HEADER)
                if idx < 0:
                    skip(len(buf))
                    break
                skip(idx)
                if len(buf) < FRAME_LENGTH:
                    break

            ptype = buf[1]

            # 分支 1：维特 20 字节合并协议 (0x55 0x61 / 0x55 0x71)
            if ptype in VALID_20B_TYPES:
                # 首个运动帧需要后续帧头确认。匹配当前查询地址的寄存器应答可单独到达。
                expected = (
                    ptype == 0x71 and struct.unpack_from("<H", buf, 2)[0] == pending_register
                )
                need = FRAME_LENGTH_20B if self._locked_20b or expected else FRAME_LENGTH_20B + 2
                if len(buf) < need:
                    break
                if len(buf) >= FRAME_LENGTH_20B + 2:
                    next_is_20b = (buf[FRAME_LENGTH_20B] == FRAME_HEADER) and (
                        buf[FRAME_LENGTH_20B + 1] in VALID_20B_TYPES
                    )
                    if not next_is_20b:
                        # 若已锁定但后续失配，解除锁定并滑 1 字节重同步
                        self._locked_20b = False
                        skip(1)
                        continue
                    self._locked_20b = True

                if ptype == 0x61:
                    vals = struct.unpack_from("<9h", buf, 2)
                else:
                    # 0x71: reg_start(uint16) + 8 个 int16 寄存器
                    reg_start = struct.unpack_from("<H", buf, 2)[0]
                    reg_vals = struct.unpack_from("<8h", buf, 4)
                    vals = (reg_start, *reg_vals)
                    self.last_registers = reg_vals

                del buf[:FRAME_LENGTH_20B]
                self.diag.valid_frames += 1
                self.protocol_mode = "20B_BLE5"
                packets.append((ptype, vals))
                continue

            # 分支 2：维特经典 11 字节协议 (0x55 0x50..0x5F)
            if ptype in VALID_PACKET_TYPES:
                if calc_checksum(buf[:10]) != buf[10]:
                    skip(1, checksum_error=True)
                    continue

                vals = struct.unpack_from("<4h", buf, 2)
                del buf[:FRAME_LENGTH]
                self.diag.valid_frames += 1
                self.protocol_mode = "11B_BT2"
                if ptype == 0x5F:
                    self.last_registers = vals
                packets.append((ptype, vals))
                continue

            # 未知类型字节，滑动 1 字节继续寻找 0x55 帧头
            skip(1)

        if len(buf) > self._max_buffer:
            skip(len(buf))
        return packets


class AttitudeZeroCalibrator:
    """上位机软件姿态相对零点校准器。

    解决 BWT901CL 在 9 轴模式下硬件指令无法清零 Yaw 以及无需频繁擦写传感器 Flash 的问题：
    记录参考零位四元数 q_ref，后续实时姿态 q_rel = q_ref* ⊗ q_raw。
    """

    def __init__(self) -> None:
        self._q_ref_inv: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
        self._roll_offset = 0.0
        self._pitch_offset = 0.0
        self._yaw_offset = 0.0
        self.is_calibrated = False

    def capture_zero(self, raw_roll: float, raw_pitch: float, raw_yaw: float,
                     raw_quat: Optional[tuple[float, float, float, float]] = None) -> None:
        q0 = quat_normalize(raw_quat) if raw_quat is not None else euler_zyx_to_quat(raw_roll, raw_pitch, raw_yaw)
        self._q_ref_inv = quat_conjugate(q0)
        self._roll_offset = raw_roll
        self._pitch_offset = raw_pitch
        self._yaw_offset = raw_yaw
        self.is_calibrated = True

    def clear_zero(self) -> None:
        self._q_ref_inv = (1.0, 0.0, 0.0, 0.0)
        self._roll_offset = 0.0
        self._pitch_offset = 0.0
        self._yaw_offset = 0.0
        self.is_calibrated = False

    def apply(
        self,
        raw_roll: float,
        raw_pitch: float,
        raw_yaw: float,
        raw_quat: tuple[float, float, float, float],
    ) -> tuple[float, float, float, tuple[float, float, float, float]]:
        if not self.is_calibrated:
            return raw_roll, raw_pitch, raw_yaw, quat_normalize(raw_quat)
        q_rel = quat_normalize(quat_multiply(self._q_ref_inv, quat_normalize(raw_quat)))
        roll, pitch, yaw = quat_to_euler_zyx(q_rel)
        return roll, pitch, yaw, q_rel


class ImuSampleAssembler:
    """将分帧到达的 0x51/0x52/0x53/0x54/0x59 聚合为单时刻 ImuSample（以 0x53 帧为主触发节拍）。"""

    def __init__(self, calibrator: Optional[AttitudeZeroCalibrator] = None) -> None:
        self.calibrator = calibrator or AttitudeZeroCalibrator()
        self._state: dict[str, float | int | bool] = {}
        self._raw_quat: Optional[tuple[float, float, float, float]] = None
        self.last_sample: Optional[ImuSample] = None
        self.last_quat_norm: float = 1.0

    def push_packets(
        self,
        packets: Iterable[tuple[int, tuple[int, ...]]],
        timestamp_s: float,
    ) -> list[ImuSample]:
        emitted: list[ImuSample] = []
        for ptype, v in packets:
            if ptype == 0x51:
                self._state["ax"] = v[0] * ACC_SCALE_G
                self._state["ay"] = v[1] * ACC_SCALE_G
                self._state["az"] = v[2] * ACC_SCALE_G
                self._state["temp_c"] = v[3] / 100.0
            elif ptype == 0x52:
                self._state["gx"] = v[0] * GYRO_SCALE_DPS
                self._state["gy"] = v[1] * GYRO_SCALE_DPS
                self._state["gz"] = v[2] * GYRO_SCALE_DPS
                vol = v[3] / 100.0
                if 2.5 <= vol <= 5.5:
                    self._state["battery_v"] = vol
            elif ptype == 0x54:
                self._state["mx"] = v[0] * MAG_SCALE_UT
                self._state["my"] = v[1] * MAG_SCALE_UT
                self._state["mz"] = v[2] * MAG_SCALE_UT
                self._state["temp_c"] = v[3] / 100.0
                self._state["has_mag_frame"] = True
            elif ptype == 0x59:
                rq = (v[0] * QUAT_SCALE, v[1] * QUAT_SCALE, v[2] * QUAT_SCALE, v[3] * QUAT_SCALE)
                self.last_quat_norm = math.sqrt(sum(c * c for c in rq))
                self._raw_quat = quat_normalize(rq)
                self._state["has_quat_frame"] = True
            elif ptype == 0x71 and len(v) >= 9:
                reg_start = v[0]
                regs = v[1:]
                if reg_start == 0x3A:
                    self._state["mx"] = regs[0] * MAG_SCALE_UT
                    self._state["my"] = regs[1] * MAG_SCALE_UT
                    self._state["mz"] = regs[2] * MAG_SCALE_UT
                    self._state["has_mag_frame"] = True
                    if 500 <= regs[6] <= 7500:
                        self._state["temp_c"] = regs[6] / 100.0
                elif reg_start == 0x40:
                    if 500 <= regs[0] <= 7500:
                        self._state["temp_c"] = regs[0] / 100.0
                elif reg_start == 0x51:
                    rq = (
                        regs[0] * QUAT_SCALE,
                        regs[1] * QUAT_SCALE,
                        regs[2] * QUAT_SCALE,
                        regs[3] * QUAT_SCALE,
                    )
                    nrm = math.sqrt(sum(c * c for c in rq))
                    if 0.5 <= nrm <= 1.5:
                        self.last_quat_norm = nrm
                        self._raw_quat = quat_normalize(rq)
                        self._state["has_quat_frame"] = True
                elif reg_start == 0x64:
                    if 250 <= regs[0] <= 550:
                        self._state["battery_v"] = regs[0] / 100.0
                    elif 500 < regs[0] <= 7500:
                        self._state["temp_c"] = regs[0] / 100.0
            elif ptype == 0x61 and len(v) >= 9:
                # 维特 20 字节合并帧：单包即含完整 9 轴 Acc + Gyro + Euler
                self._state["ax"] = v[0] * ACC_SCALE_G
                self._state["ay"] = v[1] * ACC_SCALE_G
                self._state["az"] = v[2] * ACC_SCALE_G
                self._state["gx"] = v[3] * GYRO_SCALE_DPS
                self._state["gy"] = v[4] * GYRO_SCALE_DPS
                self._state["gz"] = v[5] * GYRO_SCALE_DPS
                raw_roll = v[6] * ANGLE_SCALE_DEG
                raw_pitch = v[7] * ANGLE_SCALE_DEG
                raw_yaw = v[8] * ANGLE_SCALE_DEG
                base_q = euler_zyx_to_quat(raw_roll, raw_pitch, raw_yaw)
                roll, pitch, yaw, q_rel = self.calibrator.apply(raw_roll, raw_pitch, raw_yaw, base_q)
                sample = ImuSample(
                    t=timestamp_s,
                    roll=roll,
                    pitch=pitch,
                    yaw=yaw,
                    raw_roll=raw_roll,
                    raw_pitch=raw_pitch,
                    raw_yaw=raw_yaw,
                    ax=float(self._state.get("ax", 0.0)),
                    ay=float(self._state.get("ay", 0.0)),
                    az=float(self._state.get("az", 1.0)),
                    gx=float(self._state.get("gx", 0.0)),
                    gy=float(self._state.get("gy", 0.0)),
                    gz=float(self._state.get("gz", 0.0)),
                    mx=float(self._state.get("mx", 0.0)),
                    my=float(self._state.get("my", 0.0)),
                    mz=float(self._state.get("mz", 0.0)),
                    q0=q_rel[0],
                    q1=q_rel[1],
                    q2=q_rel[2],
                    q3=q_rel[3],
                    temp_c=float(self._state.get("temp_c", 25.0)),
                    battery_v=float(self._state.get("battery_v", 3.90)),
                    firmware_ver=0x5061,
                    has_quat_frame=True,
                    has_mag_frame=bool(self._state.get("has_mag_frame", False)),
                )
                self.last_sample = sample
                emitted.append(sample)
            elif ptype == 0x53:
                raw_roll = v[0] * ANGLE_SCALE_DEG
                raw_pitch = v[1] * ANGLE_SCALE_DEG
                raw_yaw = v[2] * ANGLE_SCALE_DEG
                ver = v[3] & 0xFFFF
                base_q = self._raw_quat if self._raw_quat is not None else euler_zyx_to_quat(raw_roll, raw_pitch, raw_yaw)
                roll, pitch, yaw, q_rel = self.calibrator.apply(raw_roll, raw_pitch, raw_yaw, base_q)

                sample = ImuSample(
                    t=timestamp_s,
                    roll=roll,
                    pitch=pitch,
                    yaw=yaw,
                    raw_roll=raw_roll,
                    raw_pitch=raw_pitch,
                    raw_yaw=raw_yaw,
                    ax=float(self._state.get("ax", 0.0)),
                    ay=float(self._state.get("ay", 0.0)),
                    az=float(self._state.get("az", 1.0)),
                    gx=float(self._state.get("gx", 0.0)),
                    gy=float(self._state.get("gy", 0.0)),
                    gz=float(self._state.get("gz", 0.0)),
                    mx=float(self._state.get("mx", 0.0)),
                    my=float(self._state.get("my", 0.0)),
                    mz=float(self._state.get("mz", 0.0)),
                    q0=q_rel[0],
                    q1=q_rel[1],
                    q2=q_rel[2],
                    q3=q_rel[3],
                    temp_c=float(self._state.get("temp_c", 25.0)),
                    battery_v=float(self._state.get("battery_v", 3.70)),
                    firmware_ver=ver,
                    has_quat_frame=bool(self._state.get("has_quat_frame", False)),
                    has_mag_frame=bool(self._state.get("has_mag_frame", False)),
                )
                self.last_sample = sample
                emitted.append(sample)
        return emitted
