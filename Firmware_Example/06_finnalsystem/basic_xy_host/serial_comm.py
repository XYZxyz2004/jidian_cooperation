"""基于 PySide6 QThread + PySerial 的 STM32 USB-CDC 串口通信驱动。"""
from __future__ import annotations

import threading
import time
from typing import List, Optional, Tuple

from PySide6.QtCore import QThread, Signal

from .protocol import FrameStreamParser


def list_serial_ports() -> List[Tuple[str, str]]:
    """扫描当前可用串口，返回 [(device, display_label), ...]。"""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    result: List[Tuple[str, str]] = []
    for p in list_ports.comports():
        desc = p.description or "Serial Device"
        result.append((p.device, f"{p.device} ({desc})"))
    return result


class SerialWorker(QThread):
    """独立后台串口接收线程，收包通过 Qt Signal 安全转发到主界面。"""

    frame_received = Signal(int, bytes, bytes)  # cmd, payload, raw_frame
    connection_changed = Signal(bool, str)
    error_raised = Signal(str)

    def __init__(self, port: str, baudrate: int = 115200, parent=None) -> None:
        super().__init__(parent)
        self.port = port
        self.baudrate = baudrate
        self._running = False
        self._lock = threading.Lock()
        self._ser = None
        self._parser = FrameStreamParser()

    def is_connected(self) -> bool:
        with self._lock:
            return self._ser is not None and bool(getattr(self._ser, "is_open", False))

    def send_bytes(self, data: bytes) -> bool:
        with self._lock:
            if self._ser is None or not getattr(self._ser, "is_open", False):
                return False
            try:
                self._ser.write(data)
                self._ser.flush()
                return True
            except Exception as exc:
                self.error_raised.emit(f"串口发送失败：{exc}")
                return False

    def stop_worker(self) -> None:
        self._running = False
        self.wait(1500)

    def run(self) -> None:
        try:
            import serial
        except ImportError:
            self.error_raised.emit("未安装 pyserial，请执行 pip install pyserial")
            self.connection_changed.emit(False, "缺少 pyserial")
            return

        ser: Optional[serial.Serial] = None
        try:
            ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=0.04,
                write_timeout=0.5,
            )
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            with self._lock:
                self._ser = ser
            self._running = True
            self._parser.reset()
            self.connection_changed.emit(True, f"已连接 {self.port} @ {self.baudrate} bps")
        except Exception as exc:
            self.error_raised.emit(f"打开串口 {self.port} 失败：{exc}")
            self.connection_changed.emit(False, f"连接失败：{exc}")
            return

        try:
            while self._running:
                try:
                    with self._lock:
                        waiting = ser.in_waiting if ser.is_open else 0
                        chunk = ser.read(waiting if waiting > 0 else 1) if ser.is_open else b""
                except Exception as exc:
                    if self._running:
                        self.error_raised.emit(f"串口读取中断：{exc}")
                    break

                if chunk:
                    for cmd, payload, raw in self._parser.feed(chunk):
                        self.frame_received.emit(cmd, payload, raw)
                else:
                    time.sleep(0.005)
        finally:
            with self._lock:
                self._ser = None
                if ser is not None and ser.is_open:
                    try:
                        ser.close()
                    except Exception:
                        pass
            self.connection_changed.emit(False, f"已断开 {self.port}")
