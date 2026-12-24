"""三栏工作台。所有有限运动经同一队列进入唯一的 J18 会话。"""
from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QEvent, QTimer, Qt, Signal
from PySide6.QtWidgets import QAbstractSpinBox, QApplication, QComboBox, QWidget

from basic_xy_host.control import AXIS_NAMES, HOME_NAMES
from basic_xy_host.main_window import BasicXYMainWindow
from basic_xy_host.protocol import CommandType
from .stage_workspace import build_editor
from basic_xy_host.serial_comm import is_stage_usb, stage_usb_ports
from ..config import OUTPUT_DIR
from ..ink.bench import Window
from ..ink.ui import ICONS


class PlatformPage(BasicXYMainWindow):
    """直接复用基础版的收发线程、指令、回执计时和位置画布。"""

    scan_requested = Signal()

    def __init__(self):
        super().__init__()
        self._next_ext_probe = 0.0
        self.chk_auto_poll.setToolTip("指令缓冲区需要持续轮询 J18 扩展状态，关闭后暂停发送")
        self.setMinimumSize(0, 0)
        self.cmb_arc_dir.setItemText(0, "逆时针")
        self.cmb_arc_dir.setItemText(1, "顺时针")
        self.setStyleSheet("""
            QMainWindow, QScrollArea, QScrollArea > QWidget > QWidget {background:#f6f8fc;}
            QGroupBox {background:#fff; border:1px solid #dbe2ec; border-radius:6px;
                margin-top:10px; padding:10px 8px 8px; font-weight:bold; color:#203e65;}
            QGroupBox::title {subcontrol-origin:margin; left:10px; padding:0 5px;}
            QTabWidget::pane {background:white; border:1px solid #dbe2ec; border-radius:4px;}
            QTabBar::tab {background:#f6f8fc; color:#415473; padding:7px 10px;}
            QTabBar::tab:selected {background:#e4edff; color:#184aa9; border-bottom:2px solid #2359dc;}
            QPushButton {padding:5px 8px;}
            QPushButton#PrimaryBtn:enabled, QPushButton#SuccessBtn:enabled {
                background:#2359dc; border-color:#2359dc; color:white; font-weight:bold;}
            QPushButton#PrimaryBtn:hover, QPushButton#SuccessBtn:hover {background:#194bc4;}
            QPushButton#DangerBtn {background:#c23f36; color:white; border-color:#c23f36;}
            QPushButton#DangerBtn:hover {background:#ab3129;}
            QComboBox, QSpinBox, QDoubleSpinBox {font-size:12px; min-height:18px;}
            QSpinBox {padding:4px 6px; border:1px solid #ced9e6; border-radius:4px; background:#f8fafc;}
            QPlainTextEdit {padding:8px; font-size:12px; border-radius:4px;}
            QStatusBar {padding:3px; background:#eef3fc;}
            QStatusBar QLabel {color:#405774;}
        """)
        self.lbl_mouse_coord.setStyleSheet('color:#405774; font:12px "Consolas";')
        self.stop_key.setEnabled(False)  # 全局 Esc 由外层窗口处理
        self.home_key.setEnabled(False)
        self.lbl_sb_left.setText("H 回零  ·  Esc 通过 J18 急停  ·  切页保留当前任务")

    @property
    def port(self) -> str:
        return self._worker.port if self._worker is not None else ""

    @property
    def busy(self) -> bool:
        return self._worker is not None

    def _refresh_ports(self) -> None:
        self.scan_requested.emit()

    def populate(self, ports) -> None:
        if self.busy:
            return
        ports = stage_usb_ports(ports)
        old = self.cmb_port.currentData()
        self._set_ports([(p.device, f"{p.device} · {p.description or '串口'}") for p in ports])
        if not ports:
            self.cmb_port.setItemText(0, "未检测到 J18 USB")
        elif not old:
            boards = [p.device for p in ports if is_stage_usb(p)]
            self.cmb_port.setPlaceholderText("选择 J18 串口")
            self.cmb_port.setCurrentIndex(self.cmb_port.findData(boards[0]) if len(boards) == 1 else -1)

    def _connect_serial(self, port: str) -> None:
        host = self.window()
        if getattr(host, "mode", None) == "serial" and port.casefold() == host.source.casefold():
            self.append_log("该端口正在采集 IMU，请选择平台 J18 串口")
            return
        self._next_ext_probe = 0.0
        super()._connect_serial(port)


class QueuedPlatform(PlatformPage):
    """The four finite-motion editors only append jobs, even while the device is busy."""

    queue_input_enabled = True

    def _build_ui(self):
        build_editor(self)

    def _manual_move(self, x, y, speed, *, relative=False):
        job = self.window().drawing.enqueue_move(
            x, y, speed, relative=relative, source="手动相对" if relative else "手动绝对"
        )
        self._report_job(job)

    def _manual_path(self, path, desc):
        arc = path.segments[-1][0] == CommandType.ARC_INTERP
        job = self.window().drawing.enqueue_path(path, source="手动圆弧" if arc else "手动直线")
        self._report_job(job)

    def _report_job(self, job):
        if job is not None:
            self.append_log(f"#{job.number:03d}  {job.source}已入队")
        else:
            self.append_log("未能加入队列，请检查指令及队列状态")

    def append_log(self, msg):
        super().append_log(msg)
        self.feedback.setText(msg)
        self.feedback.setToolTip(msg)

    def _refresh_controls(self):
        super()._refresh_controls()
        # A parameter preview must not overwrite the path that is being executed.
        available = self.active_task is None and self.unresolved is None
        for widget in (self.line_preview, self.arc_preview, getattr(self, "clear_trail", None)):
            if widget is not None:
                widget.setEnabled(available)
        status = self.control_status
        for i, widget in enumerate(self.monitor.modes):
            if status is None:
                value = "—"
            elif status.platform_mode == 3:
                value = HOME_NAMES[(status.home_x, status.home_y)[i]]
            else:
                value = AXIS_NAMES[(status.x_mode, status.y_mode)[i]]
            widget.setText(value)


class FusionWindow(Window):
    def __init__(self, output: Path = OUTPUT_DIR):
        super().__init__(Path(output) / "XY调试", QueuedPlatform())
        self.workspace = self.session
        self.setStyleSheet(self.styleSheet() + """
            QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {
                background:transparent; width:17px; border:0;}
            QAbstractSpinBox::up-arrow {image:url("UP"); width:11px; height:11px;}
            QAbstractSpinBox::down-arrow {image:url("DOWN"); width:11px; height:11px;}
        """.replace("UP", (ICONS / "chevron-up.svg").as_posix()).replace(
            "DOWN", (ICONS / "chevron-down.svg").as_posix()
        ))
        self.workspace.home_key.setEnabled(True)
        self.workspace.btn_connect.setToolTip("连接或断开 J18，首次就绪时已有任务可立即启动")
        self.workspace.lbl_sb_left.setText("H 机械回零  ·  Esc 急停  ·  关闭轮询会暂停队列")
        self.workspace.scan_requested.connect(self.ports)
        self.workspace.link_changed.connect(self.stage_changed)
        self.workspace.control_changed.connect(self.stage_changed)
        self.workspace.stage_status_changed.connect(self._refresh_stage_label)
        self.stage_changed()
        QApplication.instance().installEventFilter(self)

    def stage_changed(self):
        stage = self.workspace
        if self.closing:
            if not stage.busy:
                QTimer.singleShot(0, self.close)
            return
        self._refresh_stage_label()

    def _refresh_stage_label(self):
        stage = self.workspace
        stage.btn_connect.setAccessibleName(stage.btn_connect.text())
        self.stage_link.setText(
            f"平台 {stage.port} · {stage.motion_state.value}" if stage.online else
            f"平台 {stage.port} · 手动快照" if stage.busy and stage.canvas.snapshot else
            f"平台 {stage.port} · 未就绪" if stage.busy else "平台离线"
        )

    def emergency(self):
        self.workspace.cmd_stop()
        if self.workspace.port:
            self.notify("请核对平台急停回执与实际状态")
        else:
            self.notify("J18 未连接，无法发送急停，请立即在现场确认停机", True)

    def eventFilter(self, obj, event):
        if (event.type() == QEvent.Wheel and isinstance(obj, (QAbstractSpinBox, QComboBox))
                and self.isAncestorOf(obj) and not obj.hasFocus()):
            event.ignore()
            return True
        if (event.type() == QEvent.KeyPress and event.key() == Qt.Key_Escape
                and self.isVisible() and not self.closing and isinstance(obj, QWidget)):
            owner = obj.window()
            while owner is not None:
                if owner is self:
                    if not event.isAutoRepeat():
                        self.emergency()
                    return obj.window() is self
                owner = owner.parentWidget()
        return super().eventFilter(obj, event)

    def closeEvent(self, event):
        if not self.closing:
            self.closing = True
            self.drawing.emergency_stop()
            QApplication.instance().removeEventFilter(self)
            self.workspace._disconnect_serial()
        super().closeEvent(event)
