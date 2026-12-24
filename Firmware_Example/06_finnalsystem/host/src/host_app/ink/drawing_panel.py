"""One FIFO for confirmed strokes, manual interpolation and point moves."""

from __future__ import annotations

from dataclasses import dataclass, field
from itertools import groupby
from time import strftime
from typing import TYPE_CHECKING

from PySide6.QtCore import QRect, QSize, Qt, Signal
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QApplication,
    QDialog,
    QFrame,
    QHBoxLayout,
    QListWidget,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QStyle,
    QStyledItemDelegate,
    QVBoxLayout,
)

from basic_xy_host.control import move_endpoint
from basic_xy_host.protocol import CommandBuilder, CommandType, MotionPath

from .shape_packet import ShapePacket
from .shapes import NAMES, drawing_error
from .ui import BLUE, glyph, label

if TYPE_CHECKING:
    from basic_xy_host.control import MotionTask


@dataclass(frozen=True)
class PointMove:
    x: float
    y: float
    speed: int
    relative: bool

    @property
    def frame(self):
        command = CommandBuilder.move_rel if self.relative else CommandBuilder.move_abs
        return command(self.x, self.y, self.speed)


@dataclass(eq=False)
class DrawingJob:
    number: int
    payload: ShapePacket | MotionPath | PointMove
    source: str
    round_id: int | None = None
    state: str = "待发送"
    detail: str = ""
    task: MotionTask | None = None
    created: str = field(default_factory=lambda: strftime("%H:%M:%S"))
    accepted: str | None = None
    ended: str | None = None

    @property
    def packet(self):
        return self.payload if isinstance(self.payload, ShapePacket) else None

    @property
    def move(self):
        return self.payload if isinstance(self.payload, PointMove) else None

    @property
    def path(self):
        if self.packet:
            return self.packet.path
        return self.payload if isinstance(self.payload, MotionPath) else None

    @property
    def task_id(self):
        return self.task.task_id if self.task else None

    @property
    def session_id(self):
        return self.task.session_id if self.task else None

    @property
    def task_frame(self):
        return self.task.frame if self.task else None

    @property
    def identifier(self):
        text = f"#{self.number:03d} · {self.source}"
        if self.round_id is not None:
            text += f" 第 {self.round_id} 笔"
        if self.session_id is not None:
            text += f" · 会话 {self.session_id}"
        if self.task_id is not None:
            text += f" · 任务 {self.task_id}"
        return text

    @property
    def summary(self):
        if self.move:
            p = self.move
            return f"03 ({p.x:+g}, {p.y:+g})" if p.relative else f"02 ({p.x:g}, {p.y:g})"
        groups = []
        for code, group in groupby(segment[0] for segment in self.path.segments):
            count = sum(1 for _ in group)
            groups.append(f"{code:02X}" if count == 1 else f"{code:02X} × {count}")
        records = "→".join(groups)
        if self.packet:
            name = NAMES[self.packet.kind]
        else:
            name = "圆弧" if self.path.segments[-1][0] == CommandType.ARC_INTERP else "直线"
        return records if name in self.source else f"{name} {records}"

    @property
    def parameters(self):
        if self.move:
            p = self.move
            text = f"({p.x:g}, {p.y:g}) mm · {p.speed} mm/s"
            if p.relative and self.task:
                x, y = self.task.endpoint
                text += f" · 终点 ({x:.2f}, {y:.2f}) mm"
            return text
        x, y = self.path.endpoint
        size = f"{self.packet.size_text} · " if self.packet else ""
        first = self.path.segments[0]
        start = ""
        if first[0] == CommandType.MOVE_ABS:
            precision = 6 if any(abs(v - round(v, 2)) >= 0.0001 for v in first[1:]) else 2
            start = f"起点 ({first[1]:.{precision}f}, {first[2]:.{precision}f}) → "
        return f"{size}{start}终点 ({x:.2f}, {y:.2f}) mm · {self.path.speed} mm/s"

    @property
    def wire_data(self):
        if self.task_frame:
            return "任务报文", self.task_frame
        if self.move:
            return "点位预览", self.move.frame
        return "路径预览", self.path.payload()


class QueueRow(QStyledItemDelegate):
    """Align queue numbers, sources and progress without per-item widgets."""

    def paint(self, painter, option, index):
        fields = index.data(Qt.UserRole)
        if not fields:
            return
        number, source, summary, task, state = fields
        color = index.data(Qt.ForegroundRole).color()
        rect = option.rect.adjusted(6, 0, -6, 0)
        metrics = option.fontMetrics
        painter.save()
        if option.state & QStyle.State_Selected:
            painter.fillRect(option.rect, QColor("#e9f1ff"))
        elif option.state & QStyle.State_MouseOver:
            painter.fillRect(option.rect, QColor("#f4f7fc"))
        painter.setFont(option.font)
        painter.setRenderHint(painter.RenderHint.Antialiasing)
        width = metrics.horizontalAdvance("执行中 5/5") + 12
        badge = QRect(rect.right() - width, rect.top() + 3, width, rect.height() - 6)
        fill = QColor(color)
        fill.setAlpha(23)
        painter.setPen(Qt.NoPen)
        painter.setBrush(fill)
        painter.drawRoundedRect(badge, 4, 4)
        painter.setPen(color)
        painter.drawText(badge, Qt.AlignCenter, state)
        rect.setRight(badge.left() - 7)
        if task:
            painter.setPen(QColor("#536887"))
            painter.drawText(rect, Qt.AlignRight | Qt.AlignVCenter, task)
            rect.setRight(rect.right() - metrics.horizontalAdvance(task) - 8)
        for text, width, ink in (
            (number, metrics.horizontalAdvance(number) + 10, "#2359dc"),
            (source, metrics.horizontalAdvance("分段复核") + 10, "#202b3e"),
            (summary, rect.width(), "#405774"),
        ):
            column = QRect(rect.left(), rect.top(), min(width, rect.width()), rect.height())
            painter.setPen(QColor(ink))
            painter.drawText(column, Qt.AlignLeft | Qt.AlignVCenter,
                             metrics.elidedText(text, Qt.ElideRight, column.width()))
            rect.setLeft(column.right() + 1)
        painter.restore()


class DrawingPanel(QFrame):
    idle = Signal()
    changed = Signal()

    def __init__(self, session):
        super().__init__()
        self.session = session
        self.pending = self.unresolved = None
        self.queue = []
        self.sequence = self._last_round = self._pause_epoch = 0
        self.warning = ""
        self.replay = self._confirming = False
        self.preview_packet = self.imu = None
        self._online = session.online
        self._build_ui()
        session.task_changed.connect(self._task_changed)
        session.stage_status_changed.connect(self.update_link)
        session.control_changed.connect(self.update_link)
        session.link_changed.connect(self.update_link)
        session.disarm_requested.connect(self.disarm)
        session.stop_requested.connect(self.emergency_stop)
        self._selection()

    def _build_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        title = QHBoxLayout()
        title.setSpacing(6)
        title.addWidget(glyph("layers", BLUE))
        title.addWidget(label("任务队列", "section"))
        self.link = label("", "minor")
        self.link.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        title.addWidget(self.link, 1)
        self.delete_button = QPushButton("删除待发")
        self.delete_button.setToolTip("删除选中的待发任务，不影响在途任务")
        self.delete_button.clicked.connect(self._delete)
        self.clear_button = QPushButton("清理")
        self.clear_button.setToolTip("清空待发及已结束任务，保留在途、待核实任务和指令记录")
        self.clear_button.clicked.connect(self._clear)
        self.history_button = QPushButton("查看记录")
        self.history_button.clicked.connect(self.show_history)
        for button in (self.delete_button, self.clear_button, self.history_button):
            button.setStyleSheet("padding:3px 6px; font-size:12px;")
            title.addWidget(button)
        layout.addLayout(title)

        self.queue_list = QListWidget()
        self.queue_list.setAccessibleName("平台任务队列")
        self.queue_list.setMinimumHeight(83)
        self.queue_list.setMaximumHeight(110)
        self.queue_list.setItemDelegate(QueueRow(self.queue_list))
        self.queue_list.setUniformItemSizes(True)
        self.queue_list.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.queue_list.setStyleSheet("""
            QListWidget {background:white; border:1px solid #d5deec; border-radius:5px;
                         font-size:12px;}
        """)
        self.empty = label("手动运动和识别任务按入队顺序执行", "minor")
        self.empty.setParent(self.queue_list.viewport())
        self.empty.move(12, 14)
        self.empty.adjustSize()
        self.queue_list.currentRowChanged.connect(self._selection)
        layout.addWidget(self.queue_list, 1)

        state = QHBoxLayout()
        self.status = label("", "caption")
        self.status.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        state.addWidget(self.status, 1)
        self.resume_button = QPushButton("确认恢复")
        self.resume_button.setObjectName("primary")
        self.resume_button.setStyleSheet("padding:3px 7px; font-size:12px;")
        self.resume_button.clicked.connect(self.resume)
        state.addWidget(self.resume_button)
        layout.addLayout(state)
        line = QHBoxLayout()
        self.command = label()
        self.command.setStyleSheet(
            'background:#edf3ff;color:#1746a6;font:13px "Consolas";padding:4px 6px;border-radius:4px;'
        )
        self.command.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.command.setTextInteractionFlags(Qt.TextSelectableByMouse)
        line.addWidget(self.command, 1)
        self.copy = QPushButton("复制")
        self.copy.setFixedWidth(54)
        self.copy.setStyleSheet("padding:3px 4px; font-size:12px;")
        self.copy.setAccessibleName("复制完整报文或路径预览")
        self.copy.clicked.connect(self.copy_command)
        line.addWidget(self.copy)
        layout.addLayout(line)

        self.history_dialog = QDialog(self)
        self.history_dialog.setWindowTitle("平台任务与指令记录")
        self.history_dialog.resize(1000, 400)
        log_layout = QVBoxLayout(self.history_dialog)
        log_layout.setContentsMargins(16, 16, 16, 16)
        log_layout.addWidget(label("本次运行最近 100 条记录  ·  选中文字后按 Ctrl+C 复制", "section"))
        self.history = QPlainTextEdit()
        self.history.setReadOnly(True)
        self.history.setStyleSheet('font: 13px "Consolas", "Microsoft YaHei UI";')
        self.history.setLineWrapMode(QPlainTextEdit.WidgetWidth)
        self.history.setMaximumBlockCount(100)
        self.history.setPlaceholderText("这里会显示任务来源、参数、指令和执行状态。")
        log_layout.addWidget(self.history)
        log_layout.addWidget(label(
            "02 绝对点位    03 相对点位    11 编号路径（02 起点定位 → 04 直线或 05 圆弧）", "caption"
        ))
        log_layout.addWidget(label(
            "路径预览仅含速度和记录。任务报文显示已提交的完整帧，独立点位指令只有 PC 队列编号。", "minor"
        ))

    def copy_command(self):
        QApplication.clipboard().setText(self.command_hex)
        self.copy.setText("已复制")

    def show_history(self):
        self.history_dialog.show()
        self.history_dialog.raise_()
        self.history_dialog.activateWindow()

    @property
    def busy(self):
        return self.pending is not None

    @property
    def paused(self):
        return bool(self.warning)

    @property
    def waiting_count(self):
        return sum(job.state == "待发送" and job is not self.pending for job in self.queue)

    @property
    def interlocked(self):
        return self.busy or self.unresolved is not None or (not self.paused and bool(self.waiting_count))

    def _head(self):
        return next((job for job in self.queue if job.state == "待发送"), None)

    def _selected(self):
        row = self.queue_list.currentRow()
        return self.queue[row] if 0 <= row < len(self.queue) else None

    def _selection(self):
        job = self._selected()
        if job:
            title, data = job.wire_data
        elif self.preview_packet:
            title, data = "路径预览", self.preview_packet.path.payload()
        else:
            title, data = "", b""
        self.command_hex = data.hex(" ").upper()
        packet = job.packet if job else self.preview_packet
        route = f"{packet.route_text}\n" if packet else ""
        self.command.setToolTip(f"{route}{title}\n{self.command_hex}" if data else "")
        self.command.setText(f"{title}  {self.command_hex[:23]} …" if data else "选择任务查看指令")
        self.copy.setToolTip(f"复制完整{title}，不会再次发送")
        self.copy.setText("复制")
        self.copy.setEnabled(bool(data))
        self.describe()

    def _delete(self):
        job = self._selected()
        if not job or job is self.pending or job.state != "待发送":
            return
        self.queue.remove(job)
        self.queue_list.takeItem(self.queue_list.currentRow())
        self.history.appendPlainText(f"{strftime('%H:%M:%S')}  {job.identifier}  已删除待发任务")
        self._selection()
        self._publish()
        self._dispatch()

    def _clear(self):
        protected = self.pending or self.unresolved
        self.queue = [protected] if protected else []
        self.queue_list.clear()
        if protected:
            self.queue_list.addItem("")
            self._update_item(protected, log=False)
            self.queue_list.setCurrentRow(0)
        self._selection()
        self._publish()

    def _update_item(self, job, *, log=True):
        item = self.queue_list.item(self.queue.index(job))
        item.setSizeHint(QSize(235, 27))
        state = job.state
        if state == "执行中" and job.detail.startswith("第 "):
            # Keep the badge compact. The full stage description is shown below the queue.
            state += " " + job.detail.removeprefix("第 ").partition(" 段")[0]
        task = f"T{job.task_id}" if job.task_id is not None else ""
        columns = (f"#{job.number:03d}", job.source, job.summary, task, state)
        item.setText("  ".join(columns))
        item.setData(Qt.UserRole, columns)
        color = {"已完成": "#247558", "执行中": "#1746a6",
                 "等待回执": "#1746a6", "待发送": "#405774"}.get(job.state, "#ae451c")
        item.setForeground(QColor(color))
        title, data = job.wire_data
        command = f"{title} {data.hex(' ').upper()}"
        timeline = f"入队 {job.created}  ·  受理 {job.accepted or '—'}  ·  结束记录 {job.ended or '—'}"
        route = f"{job.packet.route_text}\n" if job.packet else ""
        item.setToolTip(f"{timeline}\n{job.identifier} · {job.summary} · {job.parameters}\n"
                        f"{route}{job.state}  {job.detail}\n{command}")
        if log:
            self.history.appendPlainText(
                f"{strftime('%H:%M:%S')}  {job.identifier}  {job.summary}  {job.parameters}  "
                f"{job.state}  {job.detail}  {command}"
            )

    def _blocked(self):
        if self.unresolved:
            return f"#{self.unresolved.number:03d} 待核实，请先核实执行结果"
        if self.imu and self.session.port.casefold() == self.imu.casefold():
            return "IMU 与平台不能使用同一串口"
        head = self._head()
        if head and head.move:
            return self.session.move_block_reason(head.move.relative)
        return self.session.path_block_reason()

    def describe(self):
        job = self._selected()
        self.empty.setVisible(not self.queue)
        self.link.setText(f"待发 {self.waiting_count}")
        self.delete_button.setEnabled(bool(job and job is not self.pending and job.state == "待发送"))
        self.clear_button.setEnabled(len(self.queue) > int(self.busy or self.unresolved is not None))
        self.resume_button.setVisible(self.paused)
        blocked = self._blocked()
        self.resume_button.setEnabled(self.paused and not self._confirming and not self.busy and not blocked)
        self.resume_button.setToolTip(blocked or "核对现场状态并恢复后续待发任务")
        if self.paused:
            text = f"暂停 · {blocked or self.warning}"
        elif self.busy:
            job = self.pending
            suffix = f" · {job.detail}" if job.detail else ""
            text = f"#{job.number:03d} {job.state}{suffix} · Esc 急停"
        elif self._head():
            text = f"就绪后自动执行 · {blocked}" if blocked else "按入队顺序自动执行 · Esc 急停"
        elif self.preview_packet and job is None:
            text = "模拟和回放仅预览，不加入队列"
        else:
            text = blocked or "平台就绪 · 入队后自动执行"
        if self.status.text() != text:
            self.status.setText(text)
            self.status.setToolTip(text)
            self.status.setStyleSheet("color:#ae451c" if self.paused else "color:#405774")

    def _publish(self):
        if hasattr(self.session, "set_queue_pending"):
            self.session.set_queue_pending(bool(self.waiting_count))
        self.describe()
        self.changed.emit()

    def update_link(self):
        was_online, self._online = self._online, self.session.online
        if was_online and not self._online:
            self._pause("平台已断开，请核对平台状态")
        self._dispatch()
        self.describe()

    def disarm(self):
        self._pause(self.warning or "平台状态异常，请核实后恢复")

    def emergency_stop(self):
        self._pause("已请求急停，请核实后恢复")

    def _pause(self, reason):
        self._pause_epoch += 1
        if self.warning != reason:
            self.warning = reason
            self._publish()

    def resume(self):
        if not self.paused or self.busy or self._confirming or self._blocked():
            return
        epoch = self._pause_epoch
        head = self._head()
        self._confirming = True
        self.describe()
        try:
            answer = QMessageBox.question(
                self, "确认恢复任务队列",
                f"{self.warning}\n待发 {self.waiting_count} 项。恢复后平台可能立即运动。\n"
                "请确认已核实上次任务、平台停稳且工作区安全。仅执行待发任务，继续吗？",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
            )
        finally:
            self._confirming = False
        # The modal loop can process stops, disconnects and fresh platform reports.
        if (answer == QMessageBox.Yes and epoch == self._pause_epoch and head is self._head()
                and not self.busy and not self._blocked()):
            self.warning = ""
            self._publish()
            self._dispatch()
        self.describe()

    def set_source(self, mode, source):
        self.replay = mode in ("demo", "csv")
        self.imu = source if mode == "serial" else None
        if mode:
            self.clear_preview()
        self.update_link()

    def clear_preview(self):
        self.preview_packet = None
        self._selection()

    def preview(self, result):
        if not drawing_error(result):
            packet = self.preview_packet = ShapePacket.from_result(result)
            self.queue_list.setCurrentRow(-1)
            self._selection()
            self.history.appendPlainText(
                f"{strftime('%H:%M:%S')}  {NAMES[packet.kind]} {packet.size_text}  "
                f"模拟 / 回放 · 仅预览  路径预览 {packet.hex_text}"
            )

    def enqueue(self, result, *, round_id=None, source="整笔识别"):
        if self.replay or not self.imu:
            return None
        if isinstance(result, ShapePacket):
            packet = result
        else:
            if drawing_error(result):
                return None
            packet = ShapePacket.from_result(result)
        if round_id is not None:
            if round_id <= self._last_round:
                return None
            self._last_round = round_id
        return self._append(packet, source, round_id)

    def enqueue_path(self, path, source="手动路径"):
        if not isinstance(path, MotionPath):
            return None
        return self._append(path, source)

    def enqueue_move(self, x, y, speed, *, relative=False, source="手动点位"):
        low = -200 if relative else 0
        if (type(relative) is not bool or type(speed) is not int or not 1 <= speed <= 100
                or any(type(v) not in (float, int) or not low <= v <= 200 for v in (x, y))):
            return None
        return self._append(PointMove(x, y, speed, relative), source)

    def _append(self, payload, source, round_id=None):
        self.sequence += 1
        job = DrawingJob(self.sequence, payload, source, round_id)
        self.queue.append(job)
        self.queue_list.addItem("")
        self._update_item(job)
        self.queue_list.setCurrentRow(len(self.queue) - 1)
        self._publish()
        self._dispatch()
        return job

    def _dispatch(self):
        if self.busy or self.paused or self._confirming or self.unresolved:
            return
        job = self._head()
        if not job or self._blocked():
            return
        # Reserve the FIFO head before submission. A synchronous status signal
        # inside submit_path/submit_move must not send this same entry again.
        self.pending = job
        description = f"{job.source} #{job.number:03d}"
        if job.move:
            p = job.move
            job.task = self.session.submit_move(p.x, p.y, p.speed, relative=p.relative, desc=description)
        else:
            job.task = self.session.submit_path(job.path, description)
        if job.task is None:
            self.pending = None
            job.detail = self._blocked() or "未提交，请核对指令参数和目标范围"
            if job.move and self.session.stage_status is not None:
                try:
                    move_endpoint(self.session.stage_status, p.x, p.y, p.speed, relative=p.relative)
                except ValueError as exc:
                    job.detail = str(exc)
            self._update_item(job)
            self._pause(job.detail)
            self.idle.emit()
            return
        self._task_changed(job.task)
        if self._selected() is job:
            self._selection()

    def _task_changed(self, task):
        # A duplicate or unrelated task may carry exactly the same geometry.
        job = self.pending or self.unresolved
        if job is None or task is None or task is not job.task:
            return
        if (job.state, job.detail) == (task.state, task.detail):
            return
        was_busy = self.busy
        job.state, job.detail = task.state, task.detail
        if job.state in ("等待回执", "执行中"):
            if job.state == "执行中" and job.accepted is None:
                job.accepted = strftime("%H:%M:%S")
            self._update_item(job)
            self._publish()
            return

        self.pending = None
        if job.state == "待核实":
            self.unresolved = job
        else:
            self.unresolved = None
            job.ended = strftime("%H:%M:%S")
        self._update_item(job)
        if job.state != "已完成" or not was_busy:
            self._pause(f"#{job.number:03d} {job.state} · {job.detail}")
        else:
            self._publish()
            self._dispatch()
        if was_busy and not self.busy:
            self.idle.emit()
