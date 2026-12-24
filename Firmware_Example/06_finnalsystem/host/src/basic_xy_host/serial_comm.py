"""基于 PySide6 QThread + PySerial 的 STM32 USB-CDC 串口通信驱动。"""

from __future__ import annotations

import threading
import time
from collections import deque

from PySide6.QtCore import QThread, Signal

from .protocol import CommandBuilder, CommandType, FrameStreamParser

_QUERIES = (CommandType.QUERY_STATUS, CommandType.QUERY_EXT_STATUS, CommandType.QUERY_CONTROL)


def is_stage_usb(port) -> bool:
    """VID/PID of the J18 USB CDC interface in usbd_desc.c."""
    return (getattr(port, "vid", None), getattr(port, "pid", None)) == (0x0483, 0x5740)


def stage_usb_ports(ports):
    """Prefer J18 descriptors. Allow manual selection if the driver omits USB IDs."""
    ports = list(ports)
    boards = [p for p in ports if is_stage_usb(p)]
    return boards or [
        p for p in ports
        if getattr(p, "vid", None) is None and getattr(p, "pid", None) is None
    ]


def list_serial_ports() -> list[tuple[str, str]]:
    """扫描平台 USB 端口，返回 [(device, display_label), ...]。"""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    result: list[tuple[str, str]] = []
    for p in stage_usb_ports(list_ports.comports()):
        desc = p.description or "Serial Device"
        result.append((p.device, f"{p.device} ({desc})"))
    return result


class SerialWorker(QThread):
    """Own the serial handle in one thread. The GUI only submits complete frames."""

    frame_received = Signal(int, bytes, bytes)
    frame_written = Signal(bytes)
    task_discarded = Signal()
    # Timestamp at the serial boundary, even if the GUI event loop is busy.
    received_at = Signal(float, int, bytes, bytes)
    written_at = Signal(float, bytes)
    connection_changed = Signal(bool, str)
    error_raised = Signal(str)
    MAX_PENDING = 32

    def __init__(self, port: str, baudrate: int = 115200, parent=None) -> None:
        super().__init__(parent)
        self.port = port
        self.baudrate = baudrate
        self._stop = threading.Event()
        self._stop_on_close = False
        self._lock = threading.Lock()
        self._online = False
        self._pending: deque[bytes] = deque()
        self._parser = FrameStreamParser(responses_only=True)

    def is_connected(self) -> bool:
        with self._lock:
            return self._online and not self._stop.is_set()

    def send_bytes(self, data: bytes) -> bool:
        """Return whether queued. Only frame_written confirms the OS accepted all bytes."""
        if len(data) < 5 or data[1] == 0x08:  # 旧版帧也不能直接进入写队列。
            return False
        cmd = data[1]
        discarded_task = False
        with self._lock:
            if not self._online or self._stop.is_set():
                return False
            if cmd == CommandType.STOP:
                # Both pending point commands and paths belong to the PC task queue.
                discarded_task = any(f[1] in (CommandType.MOVE_ABS, CommandType.MOVE_REL,
                                              CommandType.SUBMIT_TASK) for f in self._pending)
                self._pending = deque(f for f in self._pending if f[1] in _QUERIES)
                self._pending.appendleft(bytes(data))
            else:
                if cmd in _QUERIES and data in self._pending:
                    return True
                if len(self._pending) >= self.MAX_PENDING:
                    return False
                self._pending.append(bytes(data))
        # GUI slots may query the connection, which takes the same lock.
        if discarded_task:
            self.task_discarded.emit()
        return True

    def stop_worker(self, *, send_stop: bool = False) -> None:
        # Do not wait in the GUI thread, including while a slow USB driver opens.
        with self._lock:
            self._stop_on_close |= send_stop and self._online
            self._stop.set()
            self._pending.clear()

    def _write(self, ser, frame: bytes) -> None:
        count = ser.write(frame)
        if count != len(frame):
            raise OSError(f"仅写入 {count}/{len(frame)} 字节，已停止发送")
        # flush() on Windows may block indefinitely after device removal.
        self.written_at.emit(time.monotonic(), frame)
        self.frame_written.emit(frame)

    def run(self) -> None:
        ser = None
        reason = f"已断开 {self.port}"
        phase = "打开串口"
        try:
            import serial

            if self._stop.is_set():
                return
            ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=0.01,
                write_timeout=0.25,
            )
            if self._stop.is_set():
                return
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            with self._lock:
                if self._stop.is_set():
                    return
                self._online = True
            self.connection_changed.emit(
                True, f"已连接 {self.port} @ {self.baudrate} bps"
            )
            stopped = False
            while not self._stop.is_set():
                with self._lock:
                    frame = self._pending.popleft() if self._pending else None
                if frame is not None and not self._stop.is_set():
                    phase = "写入串口"
                    self._write(ser, frame)
                    if frame[1] not in _QUERIES:
                        stopped = frame[1] == CommandType.STOP
                if self._stop.is_set():
                    break
                phase = "读取串口"
                if not ser.is_open:
                    raise OSError("串口意外关闭")
                chunk = ser.read(min(ser.in_waiting, 4096) or 1)
                if chunk and not self._stop.is_set():
                    for cmd, payload, raw in self._parser.feed(chunk):
                        self.received_at.emit(time.monotonic(), cmd, payload, raw)
                        self.frame_received.emit(cmd, payload, raw)
            if self._stop_on_close and not stopped:
                phase = "断开前急停"
                self._write(ser, CommandBuilder.stop())
        except (ImportError, OSError, ValueError, RuntimeError) as exc:
            if not self._stop.is_set() or self._stop_on_close:
                reason = f"{phase} {self.port} 失败，连接已关闭（{exc}）"
        finally:
            with self._lock:
                self._online = False
                self._pending.clear()
            if ser is not None:
                try:
                    ser.close()
                except (OSError, ValueError, RuntimeError) as exc:
                    self.error_raised.emit(f"关闭串口失败（{exc}）")
            self.connection_changed.emit(False, reason)
