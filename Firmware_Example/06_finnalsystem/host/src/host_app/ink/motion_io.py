from __future__ import annotations

import threading
import time

import serial
from PySide6.QtCore import QThread, Signal

from ..protocol.bwt901cl import (
    ACC_SCALE_G,
    ANGLE_SCALE_DEG,
    GYRO_SCALE_DPS,
    REG_AXIS6,
    Bwt901clFrameParser,
    axis_count_from_reply,
    build_read_reg,
)


class AttitudePair:
    """Accept 0x53 only in the current sensor cycle, ignoring register replies."""

    TIMEOUT = 0.04

    def __init__(self):
        self.pending = None

    def without_angle(self):
        """Keep a verified 0x51 + 0x52 even when 0x53 is lost."""
        row, self.pending = self.pending, None
        return [*row, 0.0, 0.0, 0.0, 0]

    def push(self, kind, values, now):
        if self.pending is None:
            return None
        if kind == 0x53 and now - self.pending[0] < self.TIMEOUT:
            row, self.pending = self.pending, None
            return [*row, *(x * ANGLE_SCALE_DEG for x in values[:3]), 1]
        if 0x50 <= kind <= 0x5A or kind == 0x61:
            return self.without_angle()
        return None


class ImuReader(QThread):
    batch = Signal(object)
    notice = Signal(str)
    telemetry = Signal(object)
    mode_changed = Signal(str)

    MODE_TIMEOUT = 1.0

    def __init__(self, port):
        super().__init__()
        self.port = port
        self.cancel = threading.Event()
        self._read_mode = threading.Event()

    def request_mode(self):
        """Schedule one register read on the thread that owns the IMU port."""
        self._read_mode.set()

    def _query_mode(self, port):
        self.mode_changed.emit("读取中")
        query = build_read_reg(REG_AXIS6)
        try:
            if port.write(query) == len(query):
                return time.perf_counter() + self.MODE_TIMEOUT
        except (OSError, serial.SerialException):
            # A receive-only adapter can still provide usable motion samples.
            pass
        self.mode_changed.emit("未知")
        return None

    def run(self):
        parser = Bwt901clFrameParser()
        pair = AttitudePair()
        acc = gyro = None
        last_acc = last_gyro = 0.0
        events, received = [], bytearray()
        last_emit = time.perf_counter()
        failure = None
        mode_deadline = None

        def publish(now):
            self.telemetry.emit(
                (
                    now,
                    events.copy(),
                    bytes(received),
                    parser.protocol_mode,
                    vars(parser.diag).copy(),
                )
            )
            events.clear()
            received.clear()

        try:
            with serial.Serial(
                self.port, 115200, timeout=0.02, write_timeout=0.02
            ) as port:
                port.reset_input_buffer()
                while not self.cancel.is_set():
                    if self._read_mode.is_set():
                        self._read_mode.clear()
                        if mode_deadline is None:
                            mode_deadline = self._query_mode(port)
                    chunk = port.read(port.in_waiting or 1)
                    now = time.perf_counter()
                    if mode_deadline is not None and now >= mode_deadline:
                        mode_deadline = None
                        self.mode_changed.emit("未知")
                    rows = []
                    # One USB read may span several samples and a damaged frame.
                    # Invalidate only partial pairs at their actual stream offsets.
                    losses = set()
                    packets = parser.feed(
                        chunk,
                        on_resync=losses.add,
                        pending_register=REG_AXIS6 if mode_deadline is not None else None,
                    )
                    received.extend(chunk)
                    for index, (kind, v) in enumerate(packets):
                        if index in losses:
                            acc = gyro = None
                            if pair.pending is not None:
                                rows.append(pair.without_angle())
                        paired = pair.push(kind, v, now)
                        if paired is not None:
                            rows.append(paired)
                        # A valid trailing frame also ends the 51/52 pair
                        # when an entire packet disappeared without noise.
                        if kind in (0x50, 0x51) or 0x53 <= kind <= 0x5A:
                            acc = gyro = None
                        events.append((now, kind, v, None))
                        if mode_deadline is not None and kind in (0x5F, 0x71):
                            axes = axis_count_from_reply(kind, v)
                            if axes is not None:
                                mode_deadline = None
                                self.mode_changed.emit("六轴" if axes == 6 else "九轴")
                        if kind in (0x51, 0x61):
                            acc = [x * ACC_SCALE_G for x in v[:3]]
                            last_acc = now
                        if kind in (0x52, 0x61):
                            raw = v[3:6] if kind == 0x61 else v[:3]
                            gyro = [x * GYRO_SCALE_DPS for x in raw]
                            last_gyro = now
                        if acc is not None and gyro is not None:
                            if abs(last_acc - last_gyro) < 0.04:
                                row = [now, *acc, *gyro]
                                if kind == 0x61:
                                    rows.append(
                                        [
                                            *row,
                                            *(x * ANGLE_SCALE_DEG for x in v[6:9]),
                                            1,
                                        ]
                                    )
                                else:
                                    pair.pending = row
                            acc = gyro = None
                    if len(packets) in losses:
                        acc = gyro = None
                    if pair.pending is not None and (
                        len(packets) in losses or now - pair.pending[0] >= pair.TIMEOUT
                    ):
                        rows.append(pair.without_angle())
                    if rows:
                        self.batch.emit(rows)
                    if now - last_emit >= 0.09:
                        publish(now)
                        last_emit = now
        except (OSError, serial.SerialException) as e:
            failure = f"IMU 连接失败：{e}"
        finally:
            if mode_deadline is not None:
                self.mode_changed.emit("未知")
            if pair.pending is not None:
                self.batch.emit([pair.without_angle()])
            if events or received:
                publish(time.perf_counter())
            if failure:
                self.notice.emit(failure)
