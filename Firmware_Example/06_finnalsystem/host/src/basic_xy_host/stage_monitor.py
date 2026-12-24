"""Persistent, read-only view of the stage's status and command replies."""

from collections import deque

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QFrame, QGridLayout, QHBoxLayout, QLabel, QProgressBar, QSizePolicy, QVBoxLayout

from .protocol import (
    ERROR_LABELS, F1_RESERVED_FLAG, TASK_ACK_LABELS, STATUS_LABELS,
    CommandType, ExtendedPlatformStatus, PlatformStatus, PlatformStatusInfo,
)

INK = "#203e65"
MUTED = "#64748b"
OK = "#08765b"
WARN = "#a4570a"
FAULT = "#b42318"
UNKNOWN = "—"

FENCE_BLOCKED = 1 << 1
QUEUE_NONEMPTY = 1 << 3

COMMAND_NAMES = {
    0x01: "回零", 0x02: "绝对运动", 0x03: "相对运动", 0x04: "直线插补",
    0x05: "圆弧插补", 0x06: "急停", 0x07: "状态查询",
    0x09: "软限位设置", 0x0A: "运动设置", 0x0B: "清除故障",
    0x0C: "扩展查询", 0x0E: "任务查询", 0x11: "路径任务",
}


def _label(text: str = "", style: str = "") -> QLabel:
    item = QLabel(text)
    item.setTextFormat(Qt.PlainText)
    if style:
        item.setStyleSheet(style)
    return item


def _value(label: QLabel, text: str, color: str = MUTED, background: str | None = None) -> None:
    if label.text() != text:
        label.setText(text)
    # Do not repolish the widgets on every 50 ms status update.
    style = f"color:{color};font-weight:600;"
    if background:
        style += f"background:{background};border-radius:4px;padding:2px 0;"
    if label.styleSheet() != style:
        label.setStyleSheet(style)


def _row(spacing: int = 8) -> QHBoxLayout:
    row = QHBoxLayout()
    row.setSpacing(spacing)
    return row


class StageMonitor(QFrame):
    """Only accepted status frames contribute to the displayed receive rate."""

    AXES = ("X−", "X+", "Y−", "Y+")

    def __init__(self, *, compact=False):
        super().__init__()
        self.setObjectName("stageMonitor")
        self.setAccessibleName("XY 平台实时状态")
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.setStyleSheet("""
            QFrame#stageMonitor {background:white; border:1px solid #dbe2ec; border-radius:6px;}
            QLabel {color:#586c84; font-size:13px; background:transparent; border:0;}
            QFrame#readings {background:#122035; border-radius:5px;}
            QProgressBar {background:#e4ebf5; border:none; border-radius:3px;}
            QProgressBar::chunk {background:#3473e5; border-radius:3px;}
        """)
        self._arrivals: deque[float] = deque(maxlen=21)
        self._extended: ExtendedPlatformStatus | None = None
        self._compact = compact
        layout = QVBoxLayout(self)
        if compact:
            self._build_compact(layout)
            return
        layout.setContentsMargins(13, 10, 13, 10)
        layout.setSpacing(6)

        header = _row(12)
        header.addWidget(_label("XY 平台实时状态", f"font:bold 15px 'Microsoft YaHei UI';color:{INK}"))
        header.addStretch()
        self.source = _label()
        self.source.setToolTip("最近状态帧来源。F0 仅含位置、运行状态和最近错误码。")
        self.rate = _label(UNKNOWN, "font:13px 'Consolas';color:#405774;")
        self.rate.setToolTip("按最近收到的有效 F0 / F1 状态帧计算，不计指令回执")
        self.connection = _label()
        for field in (self.source, self.rate, self.connection):
            header.addWidget(field)
        layout.addLayout(header)

        readings = QFrame()
        readings.setObjectName("readings")
        readings.setToolTip("位置与速度来自控制板的步进脉冲估算")
        metrics = QHBoxLayout(readings)
        metrics.setContentsMargins(12, 6, 12, 6)
        metrics.setSpacing(14)
        self.x, self.vx = self._axis(metrics, "X", "#69cbff")
        divider = QFrame()
        divider.setFixedWidth(1)
        divider.setStyleSheet("background:#3b4d64;")
        metrics.addWidget(divider)
        self.y, self.vy = self._axis(metrics, "Y", "#ffc36b")
        layout.addWidget(readings)

        summary = QGridLayout()
        summary.setVerticalSpacing(5)
        summary.setHorizontalSpacing(8)
        self.state, self.home, self.error = _label(), _label(), _label()
        self.fence = _label()
        summary.addWidget(_label("运行"), 0, 0)
        summary.addWidget(self.state, 0, 1)
        summary.addWidget(self.home, 0, 2)
        summary.addWidget(_label("软限位"), 0, 3)
        summary.addWidget(self.fence, 0, 4, Qt.AlignRight)
        summary.addWidget(_label("故障"), 1, 0)
        summary.addWidget(self.error, 1, 1, 1, 4)
        summary.setColumnStretch(1, 2)
        summary.setColumnStretch(2, 1)
        summary.setColumnMinimumWidth(4, 32)
        layout.addLayout(summary)

        limits = _row()
        limits.addWidget(_label("限位"))
        self.limits = []
        for name in self.AXES:
            item = _label()
            item.setAlignment(Qt.AlignCenter)
            item.setAccessibleName(f"{name} 限位开关")
            self.limits.append(item)
            limits.addWidget(item, 1)
        layout.addLayout(limits)

        queue = _row()
        queue.addWidget(_label("运动队列"))
        self.meter = QProgressBar()
        self.meter.setFixedHeight(7)
        self.meter.setTextVisible(False)
        self.meter.setAccessibleName("下位机运动队列占用")
        self.meter.setToolTip("等待执行的运动段数量，不含正在执行的运动段。队列为空时平台仍可能运动。")
        queue.addWidget(self.meter, 1)
        self.queue = _label()
        queue.addWidget(self.queue)
        layout.addLayout(queue)

        receipt = _row()
        receipt.addWidget(_label("最近回执"))
        self.ack = _label()
        self.ack.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        receipt.addWidget(self.ack, 1)
        layout.addLayout(receipt)

    def _build_compact(self, layout):
        """Share the telemetry decoder with the full monitor, one row per axis."""
        self.setStyleSheet("""
            QFrame#stageMonitor {background:#f6f9fd; border-radius:5px;}
            QLabel {font-size:12px; color:#52637b; background:transparent; border:0;}
            QProgressBar {background:#dce5f1; border:none; border-radius:2px;}
            QProgressBar::chunk {background:#3473e5;}
        """)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(4)
        header = _row(7)
        header.addWidget(_label("平台状态", f"font-weight:700;font-size:14px;color:{INK}"))
        self.state, self.home, self.connection = _label(), _label(), _label()
        header.addWidget(self.state)
        header.addWidget(self.home)
        header.addStretch()
        header.addWidget(self.connection)
        layout.addLayout(header)
        grid = QGridLayout()
        grid.setHorizontalSpacing(7)
        grid.setVerticalSpacing(4)
        self.x, self.y, self.vx, self.vy = (
            _label(UNKNOWN, f"font:bold 14px 'Consolas';color:{INK};") for _ in range(4)
        )
        self.modes = [_label(UNKNOWN), _label(UNKNOWN)]
        self.limits = [_label() for _ in self.AXES]
        for i, name in enumerate(("轴", "位置 mm", "速度 mm/s", "状态", "负限位", "正限位")):
            grid.addWidget(_label(name), 0, i, Qt.AlignCenter)
        for row, (axis, pos, vel) in enumerate((("X", self.x, self.vx), ("Y", self.y, self.vy))):
            fields = [pos, vel, self.modes[row], *self.limits[2 * row:2 * row + 2]]
            grid.addWidget(_label(axis, "font-weight:700;color:#1e54bd;"), row + 1, 0, Qt.AlignCenter)
            for i, widget in enumerate(fields, 1):
                widget.setAlignment(Qt.AlignCenter)
                widget.setAccessibleName(axis + " 轴" + ("位置", "速度", "状态", "负限位", "正限位")[i-1])
                grid.addWidget(widget, row + 1, i)
        layout.addLayout(grid)
        self.source, self.rate, self.error = _label(), _label(), _label()
        self.fence = _label()
        faults = _row(5)
        for heading, item in (("故障", self.error), ("软限位", self.fence)):
            faults.addWidget(_label(heading))
            faults.addWidget(item)
        self.error.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        faults.setStretch(1, 1)
        layout.addLayout(faults)
        self.queue, self.meter = _label(), QProgressBar()
        self.meter.setTextVisible(False)
        self.meter.setFixedHeight(5)
        self.meter.setAccessibleName("下位机待执行段数")
        self.meter.setToolTip("仅当前任务尚未启动的运动段，不含正在执行的段。")
        pending = _row(6)
        for item in (_label("板端待执行段"), self.meter, self.queue, self.source, self.rate):
            pending.addWidget(item)
        pending.setStretch(1, 1)
        layout.addLayout(pending)
        self.ack = _label()
        self.ack.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        receipt = _row()
        receipt.addWidget(_label("最近回执"))
        receipt.addWidget(self.ack, 1)
        layout.addLayout(receipt)

    @staticmethod
    def _axis(layout, axis, accent):
        grid = QGridLayout()
        grid.setVerticalSpacing(0)
        grid.setHorizontalSpacing(6)
        grid.addWidget(_label(axis, f"color:{accent};font:bold 18px 'Consolas';"), 0, 0)
        grid.addWidget(_label("速度", "color:#b3c5dc;font-size:12px;"), 1, 0)
        pos = _label(UNKNOWN, f"color:{accent};font:bold 21px 'Consolas';")
        vel = _label(UNKNOWN, "color:white;font:bold 15px 'Consolas';")
        for i, (value, unit) in enumerate(((pos, "mm"), (vel, "mm/s"))):
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            value.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            value.setAccessibleName(f"{axis} 轴{'速度' if i else '位置'} {unit}")
            grid.addWidget(value, i, 1)
            grid.addWidget(_label(unit, "color:#bbcee5;font:12px 'Consolas';"), i, 2)
        grid.setColumnStretch(1, 1)
        layout.addLayout(grid, 1)
        return pos, vel

    def set_connection(self, text: str, color: str = MUTED):
        _value(self.connection, f"● {text}", color)

    def reset(self, reason: str):
        if reason == "未收到状态":
            self.set_connection("无响应", FAULT)
        elif reason == "未连接":
            self.set_connection("离线")
        else:
            self.set_connection("串口已开" if reason == "等待状态" else reason, WARN)
        self._reset_rate()
        self._extended = None
        self._clear_indicators()
        self.source.setText(UNKNOWN)
        self.x.setText(UNKNOWN)
        self.y.setText(UNKNOWN)
        _value(self.state, reason)
        _value(self.error, UNKNOWN)
        self.error.setToolTip("")
        _value(self.ack, UNKNOWN)
        self.ack.setToolTip("")

    def _reset_rate(self):
        self._arrivals.clear()
        self.rate.setText(UNKNOWN)

    def snapshot(self):
        self._reset_rate()
        self.set_connection("手动快照", WARN)

    def clear_extended(self):
        if self._extended is None:
            return
        self._show_state(self._extended, detailed=False)
        self._extended = None
        self.source.setText(UNKNOWN)
        self._clear_indicators()

    def _clear_indicators(self):
        self.state.setToolTip("")
        self.vx.setText(UNKNOWN)
        self.vy.setText(UNKNOWN)
        for field in (self.home, self.fence, self.queue):
            _value(field, UNKNOWN)
        for name, item in zip(self.AXES, self.limits):
            _value(item, f"{name}  {UNKNOWN}", MUTED, "#f1f4f8")
        self.meter.reset()
        self.meter.setAccessibleDescription("无扩展状态")

    def _update_rate(self, arrival: float):
        times = self._arrivals
        if times and arrival < times[-1]:
            self._reset_rate()
        times.append(arrival)
        while len(times) > 1 and arrival - times[0] > 1.1:
            times.popleft()
        elapsed = arrival - times[0]
        self.rate.setText(f"{(len(times) - 1) / elapsed:.1f} Hz" if elapsed >= 0.04 else UNKNOWN)

    def _show_state(self, info: PlatformStatusInfo, detailed: bool):
        ext = info if detailed and isinstance(info, ExtendedPlatformStatus) else None
        state = STATUS_LABELS.get(info.status, info.status_text)
        if ext and ext.flags & F1_RESERVED_FLAG and info.status in (PlatformStatus.IDLE, PlatformStatus.MANUAL):
            state = "旧版状态，未就绪"
        elif info.status == PlatformStatus.MANUAL:
            state = "点位运动中" if ext else "直接运动中"
        elif ext and ext.ready:
            state = "空闲"
        color = WARN
        if info.status == PlatformStatus.ERROR or info.error:
            color = FAULT
        elif info.status == PlatformStatus.IDLE and (not ext or ext.ready):
            color = OK
        _value(self.state, state, color)

    def show_status(self, info: PlatformStatusInfo, arrival: float, automatic: bool):
        extended = isinstance(info, ExtendedPlatformStatus) and automatic
        if automatic:
            self._update_rate(arrival)
            self.set_connection("在线", OK)
        if not extended:
            self.clear_extended()
        self.source.setText("F1 扩展" if isinstance(info, ExtendedPlatformStatus) else "F0 基础")
        self.x.setText(f"{info.x:.2f}")
        self.y.setText(f"{info.y:.2f}")
        self._show_state(info, detailed=extended)
        error = f"0x{info.error:02X} {ERROR_LABELS.get(info.error, '未知错误')}" if info.error else "正常"
        _value(self.error, error, FAULT if info.error else OK)
        self.error.setToolTip(error)
        if extended:
            self._show_extended(info)

    def _show_extended(self, info: ExtendedPlatformStatus):
        self._extended = info
        self.vx.setText(f"{info.vx:.2f}")
        self.vy.setText(f"{info.vy:.2f}")
        _value(self.home, "已回零" if info.homed else "未回零", OK if info.homed else WARN)
        blocked = info.flags & FENCE_BLOCKED
        _value(self.fence, "拦截" if blocked else "正常", FAULT if blocked else OK)
        for bit, (name, item) in enumerate(zip(self.AXES, self.limits)):
            if info.limit_mask & (1 << bit):
                _value(item, f"{name}  触发", FAULT, "#ffe5e1")
            else:
                _value(item, f"{name}  正常", OK, "#e4f5ee")
        used, cap = info.queue_used, info.queue_cap
        self.meter.setRange(0, cap)
        self.meter.setValue(used)
        self.meter.setAccessibleDescription(f"已占用 {used}，容量 {cap}")
        count = f"{used} / {cap}"
        if bool(info.flags & QUEUE_NONEMPTY) != bool(used):
            _value(self.queue, f"{count} · 队列标志不符", WARN)
        else:
            _value(self.queue, count, FAULT if used == cap else INK)
        self.state.setToolTip(
            f"状态 0x{info.status:02X} · 限位 0x{info.limit_mask:02X} · 标志 0x{info.flags:02X}"
        )

    def show_ack(self, command: int, result: int):
        name = COMMAND_NAMES.get(command, "未知命令")
        errors = TASK_ACK_LABELS if command == CommandType.SUBMIT_TASK else ERROR_LABELS
        detail = errors.get(result, "未知结果") if result else "已受理"
        text = f"0x{command:02X} {name}  ·  0x{result:02X} {detail}"
        visible = (f"{name} 0x{result:02X} {detail}"
                   if self._compact and command == CommandType.HOME and result else text)
        _value(self.ack, visible, FAULT if result else OK)
        self.ack.setToolTip(text + "\n回执只表示本次指令的处理结果，运动完成需核对平台状态。")
