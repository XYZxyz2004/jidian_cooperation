"""BWT901CL 姿态传感器数据源驱动：真实串口/蓝牙 SPP 线程、多场景仿真器与虚拟手动遥感器。"""
from __future__ import annotations

import math
import threading
import time
from collections import deque
from enum import Enum
from typing import Iterable, Optional

from PySide6.QtCore import QThread, Signal

from ..config import IMU_FIXED_BAUD, IMU_TARGET_RATE_HZ
from ..protocol.bwt901cl import (
    ACC_SCALE_G,
    ANGLE_SCALE_DEG,
    AttitudeZeroCalibrator,
    Bwt901clFrameParser,
    GYRO_SCALE_DPS,
    ImuSample,
    ImuSampleAssembler,
    MAG_SCALE_UT,
    QUAT_SCALE,
    build_wit_packet,
    euler_zyx_to_quat,
)


def scan_serial_ports() -> list[tuple[str, str]]:
    """返回系统可用串口列表 [(device, description), ...]。"""
    try:
        from serial.tools import list_ports
        return [(p.device, f"{p.device} ({p.description})") for p in list_ports.comports()]
    except Exception:
        return []


class SimScenario(str, Enum):
    """内置无硬件传感器仿真剧本，覆盖五种工作模式与手势识别测试需求。"""

    MANUAL_PAD = "虚拟姿态摇杆 (鼠标/滑条实时交互)"
    CRUISE_MULTISPEED = "体感无级变速巡航 (模式一/模式三演示)"
    PRECISION_PULSES = "精密脉冲微调倾角 (模式二点动演示)"
    DRAW_CIRCLE = "空中手绘含噪圆轨迹 (模式四圆识别)"
    DRAW_RECT = "空中手绘矩形轨迹 (模式四矩形识别)"
    DRAW_FREE_WAVE = "空中手绘自由曲线 (模式四B样条平滑)"
    GESTURE_DEMO = "手势动作演示 (快速摇晃急停/旋转切模式)"


class ImuRingBuffer:
    """线程安全姿态样本环形缓存与实时帧率统计器。"""

    def __init__(self, capacity: int = 2000) -> None:
        self._lock = threading.Lock()
        self._samples: deque[ImuSample] = deque(maxlen=capacity)
        self._timestamps: deque[float] = deque(maxlen=200)
        self.rate_hz: float = 0.0

    def push(self, sample: ImuSample) -> None:
        with self._lock:
            self._samples.append(sample)
            self._timestamps.append(sample.t)
            if len(self._timestamps) >= 5:
                dt = self._timestamps[-1] - self._timestamps[0]
                if dt > 0.1:
                    self.rate_hz = (len(self._timestamps) - 1) / dt

    def latest(self) -> Optional[ImuSample]:
        with self._lock:
            return self._samples[-1] if self._samples else None

    def recent(self, count: int = 600) -> list[ImuSample]:
        with self._lock:
            items = list(self._samples)
        return items[-count:] if count < len(items) else items

    def clear(self) -> None:
        with self._lock:
            self._samples.clear()
            self._timestamps.clear()
            self.rate_hz = 0.0


class BaseImuDriver(QThread):
    """姿态传感器采集线程基类。"""

    sample_received = Signal(object)         # ImuSample
    connection_changed = Signal(bool, str)   # (connected, message)
    alert_raised = Signal(str)
    register_snapshot = Signal(int, object)  # (reg_start_addr, tuple[int, ...])

    def __init__(
        self,
        ring: ImuRingBuffer,
        calibrator: AttitudeZeroCalibrator,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.ring = ring
        self.calibrator = calibrator
        self.parser = Bwt901clFrameParser()
        self.assembler = ImuSampleAssembler(calibrator=calibrator)
        self._running = False

    def stop_driver(self) -> None:
        self._running = False
        self.wait(1500)

    def send_transaction(
        self,
        steps: Iterable[tuple[bytes, float]],
        done_message: str = "",
    ) -> bool:
        """向传感器发送寄存器配置事务（仿真源返回 False 提示使用软件校准）。"""
        return False


class SerialImuDriver(BaseImuDriver):
    """BWT901CL 物理串口 / 蓝牙 2.0 / BLE5.0 采集线程（固定默认 115200 bps）。

    可靠性设计（针对 Windows CH340 驱动特性）：
    1. 所有 read() 与 write() 均在单一采集线程内顺序执行，杜绝跨线程 Win32 Overlapped I/O 竞争导致的 RX 假死；
    2. 硬件配置事务执行期间及交互式磁校准期间自动暂停 1Hz 后台辅助寄存器查询，避免打断解锁/校准流程；
    3. 开端口关闭 DTR/RTS 脉冲，若首次打开 2.5s 内 0 字节到达自动执行一次端口复位重连。
    """

    def __init__(
        self,
        ring: ImuRingBuffer,
        calibrator: AttitudeZeroCalibrator,
        port: str,
        baudrate: int = IMU_FIXED_BAUD,
        parent=None,
    ) -> None:
        super().__init__(ring, calibrator, parent)
        self.port = port
        self.baudrate = baudrate
        self._ser = None
        self._tx_lock = threading.Lock()
        self._tx_queue: deque[tuple[bytes, float, str]] = deque()
        self._tx_next_due: float = 0.0
        self._last_read_reg_addr: int = -1
        self.suspend_aux_poll: bool = False

    def stop_driver(self) -> None:
        self._running = False
        self.wait(1800)
        # 给予 Windows CH340 驱动 120ms 释放句柄，避免紧接着重连时触发 RX 静默
        time.sleep(0.12)

    def send_transaction(
        self,
        steps: Iterable[tuple[bytes, float]],
        done_message: str = "",
    ) -> bool:
        steps_list = list(steps)
        if not steps_list:
            return False
        with self._tx_lock:
            if self._ser is None or not getattr(self._ser, "is_open", False):
                return False
            for idx, (cmd_bytes, delay_s) in enumerate(steps_list):
                msg = done_message if idx == len(steps_list) - 1 else ""
                self._tx_queue.append((cmd_bytes, float(delay_s), msg))
        return True

    def _open_port(self):
        import serial

        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = self.baudrate
        ser.bytesize = 8
        ser.parity = "N"
        ser.stopbits = 1
        ser.timeout = 0.04
        ser.write_timeout = 0.5
        ser.dtr = False
        ser.rts = False
        ser.open()
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        return ser

    def run(self) -> None:
        try:
            import serial  # noqa: F401
        except ImportError:
            self.alert_raised.emit("缺少 pyserial 库，请安装 pyserial")
            self.connection_changed.emit(False, "缺少 pyserial")
            return

        ser = None
        try:
            ser = self._open_port()
            with self._tx_lock:
                self._ser = ser
                self._tx_queue.clear()
            self._running = True
            self.parser.reset()
            self.connection_changed.emit(True, f"BWT901CL 已连接 {self.port} @ {self.baudrate} bps")
        except Exception as exc:
            self.alert_raised.emit(f"打开 BWT901CL 端口失败：{exc}")
            self.connection_changed.emit(False, f"连接失败：{exc}")
            return

        t0 = time.perf_counter()
        last_valid_frame_t = t0
        last_aux_poll_t = t0
        warned_silent = False
        auto_recovered = False
        logged_proto = False
        aux_poll_idx = 0

        try:
            while self._running:
                now = time.perf_counter()

                # 1. 在同一串口线程内按节拍顺序执行待发硬件配置事务（零跨线程竞争）
                tx_active = False
                pending_step: Optional[tuple[bytes, float, str]] = None
                with self._tx_lock:
                    if self._tx_queue:
                        tx_active = True
                        if now >= self._tx_next_due:
                            pending_step = self._tx_queue.popleft()
                    elif now < self._tx_next_due:
                        tx_active = True

                if pending_step is not None:
                    cmd_bytes, delay_s, done_msg = pending_step
                    try:
                        if len(cmd_bytes) >= 4 and cmd_bytes[0] == 0xFF and cmd_bytes[1] == 0xAA and cmd_bytes[2] == 0x27:
                            self._last_read_reg_addr = int(cmd_bytes[3])
                        ser.write(cmd_bytes)
                        ser.flush()
                        self._tx_next_due = time.perf_counter() + max(0.05, delay_s)
                        if done_msg:
                            self.connection_changed.emit(True, done_msg)
                    except Exception as exc:
                        self.alert_raised.emit(f"BWT901CL 写入指令异常：{exc}")
                        with self._tx_lock:
                            self._tx_queue.clear()

                # 2. 读取接收字节流
                try:
                    waiting = ser.in_waiting
                    chunk = ser.read(waiting if waiting > 0 else 20)
                except Exception as exc:
                    if self._running:
                        self.alert_raised.emit(f"BWT901CL 串口断开：{exc}")
                    break

                now = time.perf_counter()
                packets = self.parser.feed(chunk) if chunk else []

                if not packets:
                    elapsed_silent = now - last_valid_frame_t
                    # CH340 若首次打开 2.5s 内 0 字节静默，自动执行一次关闭-等待-重开自愈
                    if (
                        elapsed_silent > 2.5
                        and self.parser.diag.bytes_received == 0
                        and not auto_recovered
                        and not tx_active
                    ):
                        auto_recovered = True
                        self.connection_changed.emit(True, f"检测到 {self.port} 暂时无字节，正在自动复位串口重连…")
                        try:
                            with self._tx_lock:
                                self._ser = None
                            ser.close()
                            time.sleep(0.25)
                            if not self._running:
                                break
                            ser = self._open_port()
                            with self._tx_lock:
                                self._ser = ser
                            self.parser.reset()
                            last_valid_frame_t = time.perf_counter()
                            continue
                        except Exception as exc:
                            self.alert_raised.emit(f"自动复位串口失败：{exc}")
                            break

                    if elapsed_silent > 5.0 and not warned_silent and not tx_active:
                        warned_silent = True
                        d = self.parser.diag
                        self.alert_raised.emit(
                            f"超过 5 秒未收到有效 0x55 数据帧（已收字节={d.bytes_received}，错帧={d.checksum_errors}），"
                            f"请确认波特率为 115200 或检查开关/蓝牙配对"
                        )
                    continue

                last_valid_frame_t = now
                warned_silent = False
                auto_recovered = False

                if not logged_proto and self.parser.protocol_mode != "unknown":
                    logged_proto = True
                    mode_desc = (
                        "维特 20 字节合并协议 (0x55 0x61，BLE5.0 / WT901BLECL)"
                        if self.parser.protocol_mode == "20B_BLE5"
                        else "维特 11 字节标准协议 (0x55 0x51~0x59，BT2.0 / BWT901CL)"
                    )
                    self.connection_changed.emit(True, f"已自动识别协议：{mode_desc}")

                # 20 字节合并协议下（仅在非配置事务、非磁校准期间）每秒查询一次磁场(0x3A)/温度电量(0x64)
                if (
                    self.parser.protocol_mode == "20B_BLE5"
                    and not tx_active
                    and not self.suspend_aux_poll
                    and (now - last_aux_poll_t) >= 1.0
                ):
                    last_aux_poll_t = now
                    reg = 0x3A if (aux_poll_idx % 2 == 0) else 0x64
                    aux_poll_idx += 1
                    try:
                        if ser.is_open:
                            ser.write(bytes([0xFF, 0xAA, 0x27, reg, 0x00]))
                    except Exception:
                        pass

                for ptype, pvals in packets:
                    if ptype == 0x71 and len(pvals) >= 9:
                        self.register_snapshot.emit(int(pvals[0]), tuple(int(x) for x in pvals[1:]))
                    elif ptype == 0x5F and len(pvals) >= 4:
                        self.register_snapshot.emit(self._last_read_reg_addr, tuple(int(x) for x in pvals[:4]))

                samples = self.assembler.push_packets(packets, now - t0)
                for s in samples:
                    self.ring.push(s)
                    self.sample_received.emit(s)
        finally:
            with self._tx_lock:
                self._ser = None
                self._tx_queue.clear()
                if ser is not None and ser.is_open:
                    try:
                        ser.close()
                    except Exception:
                        pass
            self.connection_changed.emit(False, "BWT901CL 已断开")


class SimImuDriver(BaseImuDriver):
    """高保真 BWT901CL 协议级仿真源：先把姿态合成真实 11 字节 0x51/52/53/54/59 帧，再走解析器解包。"""

    def __init__(
        self,
        ring: ImuRingBuffer,
        calibrator: AttitudeZeroCalibrator,
        scenario: SimScenario = SimScenario.CRUISE_MULTISPEED,
        rate_hz: int = IMU_TARGET_RATE_HZ,
        parent=None,
    ) -> None:
        super().__init__(ring, calibrator, parent)
        self.scenario = scenario
        self.rate_hz = max(20, min(200, rate_hz))
        self._manual_lock = threading.Lock()
        self._manual_roll = 0.0
        self._manual_pitch = 0.0
        self._manual_yaw = 0.0
        self._sim_t = 0.0

    def set_scenario(self, scenario: SimScenario) -> None:
        self.scenario = scenario
        self._sim_t = 0.0

    def set_manual_attitude(self, roll: float, pitch: float, yaw: float = 0.0) -> None:
        with self._manual_lock:
            self._manual_roll = max(-85.0, min(85.0, roll))
            self._manual_pitch = max(-85.0, min(85.0, pitch))
            self._manual_yaw = ((yaw + 180.0) % 360.0) - 180.0

    def step_once(self, dt: float, timestamp_s: float) -> Optional[ImuSample]:
        """供离线自检同步推进一帧，经过完整二进制协议打包->解包链路。"""
        self._sim_t += dt
        roll, pitch, yaw, gx, gy, gz, extra_ax = self._synthesize_motion(self._sim_t, dt)
        raw_bytes = self.encode_bwt901cl_burst(roll, pitch, yaw, gx, gy, gz, extra_ax)
        packets = self.parser.feed(raw_bytes)
        out = self.assembler.push_packets(packets, timestamp_s)
        if out:
            self.ring.push(out[-1])
            return out[-1]
        return None

    @staticmethod
    def encode_bwt901cl_burst(
        roll: float,
        pitch: float,
        yaw: float,
        gx: float = 0.0,
        gy: float = 0.0,
        gz: float = 0.0,
        extra_ax: float = 0.0,
    ) -> bytes:
        """生成一组标准 BWT901CL 55 bytes 突发包（0x51 + 0x52 + 0x54 + 0x59 + 0x53）。"""
        r_rad = math.radians(roll)
        p_rad = math.radians(pitch)
        y_rad = math.radians(yaw)
        # 重力在机体轴分量 + 额外线性加速度
        ax_g = -math.sin(p_rad) + extra_ax
        ay_g = math.sin(r_rad) * math.cos(p_rad)
        az_g = math.cos(r_rad) * math.cos(p_rad)
        temp_i16 = int(round(26.5 * 100))
        bat_i16 = int(round(3.92 * 100))

        # 地磁北约 45 uT（水平 32 uT，垂直 -32 uT）在机体坐标系投影 -> QMC5883P raw
        mx_ut = 32.0 * math.cos(y_rad)
        my_ut = -32.0 * math.sin(y_rad)
        mz_ut = -32.0

        qw, qx, qy, qz = euler_zyx_to_quat(roll, pitch, yaw)

        p51 = build_wit_packet(
            0x51,
            (
                int(round(ax_g / ACC_SCALE_G)),
                int(round(ay_g / ACC_SCALE_G)),
                int(round(az_g / ACC_SCALE_G)),
                temp_i16,
            ),
        )
        p52 = build_wit_packet(
            0x52,
            (
                int(round(gx / GYRO_SCALE_DPS)),
                int(round(gy / GYRO_SCALE_DPS)),
                int(round(gz / GYRO_SCALE_DPS)),
                bat_i16,
            ),
        )
        p54 = build_wit_packet(
            0x54,
            (
                int(round(mx_ut / MAG_SCALE_UT)),
                int(round(my_ut / MAG_SCALE_UT)),
                int(round(mz_ut / MAG_SCALE_UT)),
                temp_i16,
            ),
        )
        p59 = build_wit_packet(
            0x59,
            (
                int(round(qw / QUAT_SCALE)),
                int(round(qx / QUAT_SCALE)),
                int(round(qy / QUAT_SCALE)),
                int(round(qz / QUAT_SCALE)),
            ),
        )
        p53 = build_wit_packet(
            0x53,
            (
                int(round(roll / ANGLE_SCALE_DEG)),
                int(round(pitch / ANGLE_SCALE_DEG)),
                int(round(yaw / ANGLE_SCALE_DEG)),
                0x2309,  # 固件版本号示例
            ),
        )
        return p51 + p52 + p54 + p59 + p53

    def _synthesize_motion(self, t: float, dt: float) -> tuple[float, float, float, float, float, float, float]:
        sc = self.scenario
        if sc == SimScenario.MANUAL_PAD:
            with self._manual_lock:
                return self._manual_roll, self._manual_pitch, self._manual_yaw, 0.0, 0.0, 0.0, 0.0

        if sc == SimScenario.CRUISE_MULTISPEED:
            # 覆盖精细区(6°) -> 中速区(15°) -> 高速区(26°) 的复合平滑倾角
            roll = 18.0 * math.sin(0.75 * t) + 6.0 * math.sin(1.9 * t)
            pitch = 16.0 * math.cos(0.60 * t)
            yaw = 15.0 * math.sin(0.3 * t)
            gx = 18.0 * 0.75 * math.cos(0.75 * t)
            gy = -16.0 * 0.60 * math.sin(0.60 * t)
            return roll, pitch, yaw, gx, gy, 4.5 * math.cos(0.3 * t), 0.0

        if sc == SimScenario.PRECISION_PULSES:
            # 每 1.4 秒产生一次 0.5 秒的单轴点动脉冲，其余时间回零区
            cycle = int(t // 1.4) % 4
            phase = t % 1.4
            amp = 14.0 if 0.2 <= phase <= 0.7 else 0.0
            dirs = [(amp, 0.0), (0.0, amp), (-amp, 0.0), (0.0, -amp)]
            roll, pitch = dirs[cycle]
            return roll, pitch, 0.0, 0.0, 0.0, 0.0, 0.0

        if sc == SimScenario.DRAW_CIRCLE:
            # 0~0.6s 静止，0.6~7.2s 匀速旋转倾角向量画出一个含轻微手抖的圆，7.2s 后回水平抬笔
            period = 9.0
            tau = t % period
            if 0.6 <= tau <= 7.2:
                ang = 2.0 * math.pi * (tau - 0.6) / 6.3
                wobble = 1.2 * math.sin(11.0 * tau)
                tilt = 17.5 + wobble
                roll = -tilt * math.sin(ang)
                pitch = tilt * math.cos(ang)
            else:
                roll = pitch = 0.0
            return roll, pitch, 0.0, 0.0, 0.0, 0.0, 0.0

        if sc == SimScenario.DRAW_RECT:
            # 按右 -> 上 -> 左 -> 下 四段倾角绘制闭合矩形，然后回平抬笔
            tau = t % 10.5
            seg_t = 2.0
            tilt = 17.0
            if 0.5 <= tau < 0.5 + seg_t:
                roll, pitch = tilt, 0.4 * math.sin(9 * tau)
            elif 0.5 + seg_t <= tau < 0.5 + 2 * seg_t:
                roll, pitch = 0.4 * math.cos(9 * tau), tilt
            elif 0.5 + 2 * seg_t <= tau < 0.5 + 3 * seg_t:
                roll, pitch = -tilt, 0.4 * math.sin(9 * tau)
            elif 0.5 + 3 * seg_t <= tau < 0.5 + 4 * seg_t:
                roll, pitch = 0.4 * math.cos(9 * tau), -tilt
            else:
                roll = pitch = 0.0
            return roll, pitch, 0.0, 0.0, 0.0, 0.0, 0.0

        if sc == SimScenario.DRAW_FREE_WAVE:
            tau = t % 8.5
            if 0.5 <= tau <= 6.8:
                roll = 15.0
                pitch = 18.0 * math.sin(2.1 * (tau - 0.5))
            else:
                roll = pitch = 0.0
            return roll, pitch, 0.0, 0.0, 0.0, 0.0, 0.0

        # GESTURE_DEMO: 0~2.5s 水平静置 -> 2.5~3.3s 快速左右摇晃 -> 4.5~5.0s 顺时针快速旋转
        tau = t % 7.0
        if 2.5 <= tau <= 3.3:
            roll = 25.0 * math.sin(28.0 * tau)
            gx = 320.0 * math.cos(28.0 * tau)
            return roll, 0.0, 0.0, gx, 0.0, 0.0, 1.6 * math.sin(28.0 * tau)
        if 4.5 <= tau <= 5.0:
            gz = -210.0
            yaw = -45.0 * ((tau - 4.5) / 0.5)
            return 0.0, 0.0, yaw, 0.0, 0.0, gz, 0.0
        return 0.2 * math.sin(2 * tau), 0.2 * math.cos(2 * tau), 0.0, 0.0, 0.0, 0.0, 0.0

    def run(self) -> None:
        self._running = True
        self.parser.reset()
        period = 1.0 / self.rate_hz
        t0 = time.perf_counter()
        next_wake = t0
        self.connection_changed.emit(True, f"BWT901CL 协议级仿真运行中 ({self.rate_hz} Hz)")
        try:
            while self._running:
                now = time.perf_counter()
                sample = self.step_once(period, now - t0)
                if sample is not None:
                    self.sample_received.emit(sample)
                next_wake += period
                sleep_s = next_wake - time.perf_counter()
                if sleep_s > 0:
                    time.sleep(sleep_s)
                else:
                    next_wake = time.perf_counter()
        finally:
            self.connection_changed.emit(False, "BWT901CL 仿真已停止")
