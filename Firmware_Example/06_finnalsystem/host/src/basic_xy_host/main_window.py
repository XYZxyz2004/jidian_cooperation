"""基于 PySide6 的基础 XY 工作台上位机主窗口。

平台控制与 IMU 识别队列共用一个 J18 写入口。
- STM32 USB-CDC 串口连接 / 基础状态 (07 → F0) 与扩展状态 (0C → F1)
- 回零 (0x01) / 紧急停止 (0x06) / 故障清除 (0x0B)
- 绝对运动 (0x02) / 相对运动 (0x03)
- 编号路径 (0x11)，一次提交起点定位 (0x02) 和直线 (0x04) / 圆弧 (0x05) 插补
- 1:1 等比例实时 XY 位置轨迹画布与通信协议日志
"""
from __future__ import annotations

import math
import time
from collections import deque

from PySide6.QtCore import Qt, QTimer, Signal, Slot
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QAbstractButton,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QStatusBar,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from .protocol import (
    ERROR_LABELS,
    F1_RESERVED_FLAG,
    F3_RESERVED_MODE,
    HOME_ERROR_LABELS,
    TASK_ACK_LABELS,
    CommandBuilder,
    CommandType,
    ExtendedPlatformStatus,
    PlatformStatus,
    PlatformStatusInfo,
    parse_ack_payload,
    parse_control_payload,
    MotionPath,
    parse_ext_status_payload,
    parse_status_payload,
)
from .control import (CONFIG, MOVES, QUERIES, TASK_COMMANDS, FRESH_SECONDS, ControlSession,
                      MotionState, MotionTask, motion_block, move_endpoint, stationary)
from .control_bar import ControlBar
from .direct_controls import DirectControls
from .serial_comm import SerialWorker, list_serial_ports
from .stage_monitor import StageMonitor
from .xy_canvas import XYCanvasWidget

STATUS_POLL_MS = 50
STATUS_TIMEOUT_MS = 1500
TASK_ACK_TIMEOUT_MS = 1500
MOVE_PROGRESS_TIMEOUT_MS = 2000
DEFAULT_BAUD = 115200


class BasicXYMainWindow(QMainWindow):
    """基础版 XY 工作台 PySide6 上位机（不含姿态传感器，专注基础运动控制）。"""

    # 融合窗口将四个运动按钮重定向到入队入口。独立窗口仍直接提交。
    queue_input_enabled = False
    link_changed = Signal()
    stage_status_changed = Signal()  # Every fresh F1 and loss of an F1 snapshot.
    stop_requested = Signal()
    task_changed = Signal(object)
    control_changed = Signal()
    disarm_requested = Signal()

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("XY 平台基础运动控制上位机 (PySide6)")
        self.resize(1320, 820)
        self.setMinimumSize(1080, 700)

        self._worker: SerialWorker | None = None
        self._stopping = False
        self._closing = False
        self._curr_x: float | None = None
        self._curr_y: float | None = None
        self._stage_status: ExtendedPlatformStatus | None = None
        self._stage_deadline = 0.0
        self._direct_writes: deque[bytes] = deque()
        self._stage_after = 0.0
        self.active_task: MotionTask | None = None
        self.unresolved: MotionTask | None = None
        self._motion_buttons: dict[QPushButton, CommandType] = {}
        self._preview_controls: list[QPushButton] = []
        self._curr_status = self._curr_error = None
        self._next_ext_probe = 0.0
        self._need_new_f1 = False
        self._queue_pending = False
        self._task_written_at = None
        self._move_position = None
        self.last_task_frame = None
        self._direct_acks = deque()
        self.control = ControlSession()

        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(STATUS_POLL_MS)
        self._poll_timer.timeout.connect(self._on_auto_poll_tick)
        self._status_timer = QTimer(self)
        self._status_timer.setSingleShot(True)
        self._status_timer.setInterval(STATUS_TIMEOUT_MS)
        self._status_timer.timeout.connect(self._on_status_timeout)
        # F0 replies can refresh the coordinate display, never the F1 homing latch.
        self._ext_timer = QTimer(self)
        self._ext_timer.setSingleShot(True)
        self._ext_timer.setTimerType(Qt.PreciseTimer)
        self._ext_timer.timeout.connect(self._invalidate_stage_status)
        self._task_timer = QTimer(self)
        self._task_timer.setSingleShot(True)
        self._task_timer.setTimerType(Qt.PreciseTimer)
        self._task_timer.setInterval(TASK_ACK_TIMEOUT_MS)
        self._task_timer.timeout.connect(self._on_task_timeout)
        self._move_progress = QTimer(self)
        self._move_progress.setSingleShot(True)
        self._move_progress.setInterval(MOVE_PROGRESS_TIMEOUT_MS)
        self._move_progress.timeout.connect(self._on_move_stalled)

        self._build_ui()
        self.stage_status_changed.connect(self._refresh_controls)
        self.link_changed.connect(self._refresh_controls)
        self._clear_status("未连接")
        self._bind_shortcuts()
        self._refresh_ports()
        self.append_log("请连接 J18 并开启轮询。执行运动前请核对回零状态和工作区。")

    # -----------------------------------------------------------------------
    # UI 构建
    # -----------------------------------------------------------------------
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setContentsMargins(10, 8, 10, 8)
        root.setSpacing(10)

        # The platform page shares vertical space with the IMU navigation bar.
        controls = QScrollArea()
        controls.setWidgetResizable(True)
        controls.setFrameShape(QScrollArea.NoFrame)
        controls.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        controls.setWidget(self._build_left_panel())
        controls.setFixedWidth(controls.widget().width() + controls.verticalScrollBar().sizeHint().width())
        self.monitor = StageMonitor()
        self.lbl_x_val, self.lbl_y_val = self.monitor.x, self.monitor.y
        self.lbl_conn_badge = self.monitor.connection
        self.lbl_state_badge = self.monitor.state
        self.lbl_err_badge = self.monitor.error
        sidebar = QVBoxLayout()
        sidebar.setSpacing(8)
        sidebar.addWidget(self.monitor)
        sidebar.addWidget(controls, 1)
        root.addLayout(sidebar)
        root.addWidget(self._build_right_panel(), 1)

        sb = QStatusBar()
        self.setStatusBar(sb)
        self.lbl_sb_left = QLabel("就绪 | 快捷键：H 回零，ESC 紧急停止")
        self.lbl_sb_right = QLabel("串口：未连接")
        sb.addWidget(self.lbl_sb_left, 1)
        sb.addPermanentWidget(self.lbl_sb_right)

    @staticmethod
    def _make_compact_combo(popup_width: int = 230) -> QComboBox:
        cmb = QComboBox()
        cmb.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        cmb.setMinimumContentsLength(6)
        cmb.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        cmb.setMinimumWidth(80)
        if cmb.view() is not None:
            cmb.view().setMinimumWidth(popup_width)
        return cmb

    def _build_left_panel(self) -> QWidget:
        panel = QWidget()
        panel.setFixedWidth(410)
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)

        lay.addWidget(self._build_connection_group())
        lay.addWidget(self._build_basic_control_group())
        lay.addWidget(self._build_motion_tabs(), 1)
        return panel

    def _build_connection_group(self) -> QGroupBox:
        g = QGroupBox("STM32 连接 · J18 USB CDC")
        lay = QGridLayout(g)
        lay.setSpacing(6)

        self.cmb_port = self._make_compact_combo(260)
        self.btn_refresh = QPushButton("刷新")
        self.btn_refresh.setFixedWidth(56)
        self.btn_refresh.clicked.connect(self._refresh_ports)

        self.btn_connect = QPushButton("连接下位机")
        self.btn_connect.setObjectName("PrimaryBtn")
        self.btn_connect.clicked.connect(self._on_toggle_connect)

        self.chk_auto_poll = QCheckBox("自动轮询状态 (50ms)")
        self.chk_auto_poll.setChecked(True)
        self.chk_auto_poll.toggled.connect(self._on_auto_poll_toggled)

        ports = QHBoxLayout()
        ports.addWidget(QLabel("端口"))
        ports.addWidget(self.cmb_port, 1)
        ports.addWidget(self.btn_refresh)
        lay.addLayout(ports, 0, 0, 1, 2)
        lay.addWidget(self.btn_connect, 1, 0)
        lay.addWidget(self.chk_auto_poll, 1, 1)
        lay.setColumnStretch(0, 1)
        return g

    def _build_basic_control_group(self) -> QGroupBox:
        g = QGroupBox("基础控制")
        grid = QGridLayout(g)
        grid.setSpacing(6)

        btn_home = QPushButton("回零 (H)")
        btn_home.setObjectName("PrimaryBtn")
        btn_home.setMinimumHeight(36)
        btn_home.clicked.connect(self.cmd_home)
        self._motion_buttons[btn_home] = CommandType.HOME

        btn_stop = QPushButton("紧急停止 (ESC)")
        btn_stop.setObjectName("DangerBtn")
        btn_stop.setMinimumHeight(36)
        btn_stop.clicked.connect(self.cmd_stop)

        btn_clear_err = QPushButton("清除故障 (0x0B)")
        btn_clear_err.clicked.connect(self.cmd_clear_error)
        self._motion_buttons[btn_clear_err] = CommandType.CLEAR_ERROR

        btn_query = QPushButton("查询状态 (0x07)")
        btn_query.clicked.connect(self.cmd_query_status)

        grid.addWidget(btn_home, 0, 0)
        grid.addWidget(btn_stop, 0, 1)
        grid.addWidget(btn_clear_err, 1, 0)
        grid.addWidget(btn_query, 1, 1)
        return g

    def _build_motion_tabs(self) -> QTabWidget:
        tabs = QTabWidget()
        tabs.addTab(self._build_tab_move(), "点位运动")
        tabs.addTab(self._build_tab_line(), "直线插补")
        tabs.addTab(self._build_tab_arc(), "圆弧插补")
        self.advanced = DirectControls(self._send_frame)
        tabs.addTab(self.advanced, "平台设置")
        self.motion_tabs = tabs
        return tabs

    @staticmethod
    def _make_coord_spin(lo: float, hi: float, val: float = 0.0) -> QDoubleSpinBox:
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setDecimals(2)
        sp.setSingleStep(5.0)
        sp.setValue(val)
        sp.setSuffix(" mm")
        return sp

    @staticmethod
    def _make_speed_spin(default: int = 10) -> QSpinBox:
        sp = QSpinBox()
        sp.setRange(1, 60)
        sp.setValue(default)
        sp.setSuffix(" mm/s")
        return sp

    def _build_tab_move(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(10)

        # 绝对运动 (0x02)
        g_abs = QGroupBox("绝对运动 (CMD 0x02)")
        ga = QGridLayout(g_abs)
        ga.setSpacing(6)
        self.spn_abs_x = self._make_coord_spin(0.0, 200.0, 50.0)
        self.spn_abs_y = self._make_coord_spin(0.0, 200.0, 50.0)
        self.spn_abs_spd = self._make_speed_spin(10)
        btn_abs = QPushButton("执行绝对运动")
        btn_abs.setObjectName("PrimaryBtn")
        btn_abs.clicked.connect(self.cmd_move_abs)
        self._motion_buttons[btn_abs] = CommandType.MOVE_ABS

        ga.addWidget(QLabel("目标 X:"), 0, 0)
        ga.addWidget(self.spn_abs_x, 0, 1)
        ga.addWidget(QLabel("目标 Y:"), 0, 2)
        ga.addWidget(self.spn_abs_y, 0, 3)
        ga.addWidget(QLabel("速度:"), 1, 0)
        ga.addWidget(self.spn_abs_spd, 1, 1)
        ga.addWidget(btn_abs, 1, 2, 1, 2)
        lay.addWidget(g_abs)

        # 相对运动 (0x03)
        g_rel = QGroupBox("相对运动 (CMD 0x03)")
        gr = QGridLayout(g_rel)
        gr.setSpacing(6)
        self.spn_rel_dx = self._make_coord_spin(-200.0, 200.0, 10.0)
        self.spn_rel_dy = self._make_coord_spin(-200.0, 200.0, 0.0)
        self.spn_rel_spd = self._make_speed_spin(10)
        btn_rel = QPushButton("执行相对运动")
        btn_rel.setObjectName("SuccessBtn")
        btn_rel.clicked.connect(self.cmd_move_rel)
        self._motion_buttons[btn_rel] = CommandType.MOVE_REL

        gr.addWidget(QLabel("ΔX:"), 0, 0)
        gr.addWidget(self.spn_rel_dx, 0, 1)
        gr.addWidget(QLabel("ΔY:"), 0, 2)
        gr.addWidget(self.spn_rel_dy, 0, 3)
        gr.addWidget(QLabel("速度:"), 1, 0)
        gr.addWidget(self.spn_rel_spd, 1, 1)
        gr.addWidget(btn_rel, 1, 2, 1, 2)
        lay.addWidget(g_rel)

        lay.addStretch(1)
        return page

    def _build_tab_line(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(8, 10, 8, 8)
        lay.setSpacing(8)

        grid = QGridLayout()
        grid.setSpacing(6)
        self.spn_line_x1 = self._make_coord_spin(0.0, 200.0, 20.0)
        self.spn_line_y1 = self._make_coord_spin(0.0, 200.0, 20.0)
        self.spn_line_x2 = self._make_coord_spin(0.0, 200.0, 140.0)
        self.spn_line_y2 = self._make_coord_spin(0.0, 200.0, 120.0)
        self.spn_line_spd = self._make_speed_spin(10)

        grid.addWidget(QLabel("起点 X1:"), 0, 0)
        grid.addWidget(self.spn_line_x1, 0, 1)
        grid.addWidget(QLabel("起点 Y1:"), 0, 2)
        grid.addWidget(self.spn_line_y1, 0, 3)
        grid.addWidget(QLabel("终点 X2:"), 1, 0)
        grid.addWidget(self.spn_line_x2, 1, 1)
        grid.addWidget(QLabel("终点 Y2:"), 1, 2)
        grid.addWidget(self.spn_line_y2, 1, 3)
        grid.addWidget(QLabel("插补速度:"), 2, 0)
        grid.addWidget(self.spn_line_spd, 2, 1, 1, 3)
        lay.addLayout(grid)

        row_aux = QHBoxLayout()
        self.btn_use_curr = QPushButton("起点设为当前位置")
        self.btn_use_curr.clicked.connect(self._on_line_use_current_start)
        btn_prev = QPushButton("在画布预览")
        btn_prev.clicked.connect(self._on_preview_line)
        self._preview_controls.append(btn_prev)
        row_aux.addWidget(self.btn_use_curr)
        row_aux.addWidget(btn_prev)
        lay.addLayout(row_aux)

        btn_exec = QPushButton("提交直线任务")
        btn_exec.setObjectName("PrimaryBtn")
        btn_exec.setMinimumHeight(36)
        btn_exec.clicked.connect(self.cmd_line_interp)
        self._motion_buttons[btn_exec] = CommandType.SUBMIT_TASK
        lay.addWidget(btn_exec)
        lay.addStretch(1)
        return page

    def _build_tab_arc(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(8, 10, 8, 8)
        lay.setSpacing(8)

        grid = QGridLayout()
        grid.setSpacing(6)
        self.spn_arc_xc = self._make_coord_spin(0.0, 200.0, 100.0)
        self.spn_arc_yc = self._make_coord_spin(0.0, 200.0, 100.0)
        self.spn_arc_r = self._make_coord_spin(1.0, 100.0, 35.0)
        self.spn_arc_a0 = QDoubleSpinBox()
        self.spn_arc_a0.setRange(-360.0, 360.0)
        self.spn_arc_a0.setDecimals(1)
        self.spn_arc_a0.setValue(0.0)
        self.spn_arc_a0.setSuffix(" °")
        self.spn_arc_a1 = QDoubleSpinBox()
        self.spn_arc_a1.setRange(-360.0, 360.0)
        self.spn_arc_a1.setDecimals(1)
        self.spn_arc_a1.setValue(180.0)
        self.spn_arc_a1.setSuffix(" °")
        self.cmb_arc_dir = self._make_compact_combo(120)
        self.cmb_arc_dir.addItem("逆时针 (CCW)", False)
        self.cmb_arc_dir.addItem("顺时针 (CW)", True)
        self.spn_arc_spd = self._make_speed_spin(10)

        grid.addWidget(QLabel("圆心 Xc:"), 0, 0)
        grid.addWidget(self.spn_arc_xc, 0, 1)
        grid.addWidget(QLabel("圆心 Yc:"), 0, 2)
        grid.addWidget(self.spn_arc_yc, 0, 3)
        grid.addWidget(QLabel("半径 R:"), 1, 0)
        grid.addWidget(self.spn_arc_r, 1, 1)
        grid.addWidget(QLabel("方向:"), 1, 2)
        grid.addWidget(self.cmb_arc_dir, 1, 3)
        grid.addWidget(QLabel("起始角:"), 2, 0)
        grid.addWidget(self.spn_arc_a0, 2, 1)
        grid.addWidget(QLabel("终止角:"), 2, 2)
        grid.addWidget(self.spn_arc_a1, 2, 3)
        grid.addWidget(QLabel("插补速度:"), 3, 0)
        grid.addWidget(self.spn_arc_spd, 3, 1, 1, 3)
        lay.addLayout(grid)

        row_btn = QHBoxLayout()
        btn_prev = QPushButton("在画布预览圆弧")
        btn_prev.clicked.connect(self._on_preview_arc)
        self._preview_controls.append(btn_prev)
        btn_exec = QPushButton("提交圆弧任务")
        btn_exec.setObjectName("PrimaryBtn")
        btn_exec.setMinimumHeight(34)
        btn_exec.clicked.connect(self.cmd_arc_interp)
        self._motion_buttons[btn_exec] = CommandType.SUBMIT_TASK
        row_btn.addWidget(btn_prev)
        row_btn.addWidget(btn_exec, 1)
        lay.addLayout(row_btn)
        lay.addStretch(1)
        return page

    def _build_right_panel(self) -> QWidget:
        panel = QWidget()
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)

        self.control_bar = ControlBar(self)
        lay.addWidget(self.control_bar)
        # XY 实时坐标与轨迹区
        g_plot = QGroupBox("XY 平台实时位置与运动轨迹")
        pl = QVBoxLayout(g_plot)
        pl.setContentsMargins(8, 12, 8, 8)
        pl.setSpacing(6)
        self.canvas = XYCanvasWidget()
        self.canvas.setMinimumHeight(165)
        self.canvas.mouse_coord_moved.connect(
            lambda x, y: self.lbl_mouse_coord.setText(f"光标坐标: ({x:.1f}, {y:.1f}) mm")
        )
        pl.addWidget(self.canvas, 1)

        bar = QHBoxLayout()
        self.lbl_mouse_coord = QLabel("光标坐标: (--, --) mm")
        self.lbl_mouse_coord.setStyleSheet("color: #94a3b8; font-family: Consolas;")
        btn_clear_trail = QPushButton("清除轨迹与预览")
        btn_clear_trail.clicked.connect(self.canvas.clear_trajectory)
        self._preview_controls.append(btn_clear_trail)
        bar.addWidget(self.lbl_mouse_coord)
        bar.addStretch(1)
        bar.addWidget(btn_clear_trail)
        pl.addLayout(bar)
        lay.addWidget(g_plot, 3)

        # 通信与运行日志区
        g_log = QGroupBox("通信指令与状态日志")
        ll = QVBoxLayout(g_log)
        ll.setContentsMargins(8, 12, 8, 8)
        ll.setSpacing(5)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(400)
        ll.addWidget(self.txt_log, 1)

        lbar = QHBoxLayout()
        self.chk_show_hex = QCheckBox("显示原始 HEX 协议帧")
        self.chk_show_hex.setChecked(False)
        btn_clr_log = QPushButton("清空日志")
        btn_clr_log.clicked.connect(self.txt_log.clear)
        lbar.addWidget(self.chk_show_hex)
        lbar.addStretch(1)
        lbar.addWidget(btn_clr_log)
        ll.addLayout(lbar)
        lay.addWidget(g_log, 1)
        return panel

    def _bind_shortcuts(self) -> None:
        for btn in self.findChildren(QAbstractButton):
            btn.setFocusPolicy(Qt.NoFocus)
        self.home_key = QShortcut(QKeySequence("H"), self)
        self.home_key.setAutoRepeat(False)
        self.home_key.activated.connect(self.cmd_home)
        self.stop_key = QShortcut(QKeySequence("Escape"), self)
        self.stop_key.setAutoRepeat(False)
        self.stop_key.activated.connect(self.cmd_stop)

    # -----------------------------------------------------------------------
    # 串口管理与轮询
    # -----------------------------------------------------------------------
    def _refresh_ports(self) -> None:
        if self._worker is not None:
            return
        try:
            ports = list_serial_ports()
        except OSError as exc:
            self.append_log(f"串口扫描失败（{exc}）")
            return
        self._set_ports(ports)

    def _set_ports(self, ports: list[tuple[str, str]]) -> None:
        if self._worker is not None:
            return
        old_port = self.cmb_port.currentData()
        self.cmb_port.clear()
        if not ports:
            self.cmb_port.addItem("未检测到串口", "")
        else:
            for dev, label in ports:
                self.cmb_port.addItem(label, dev)
            if old_port:
                # A newly assigned COM port must never silently replace an old one.
                self.cmb_port.setCurrentIndex(self.cmb_port.findData(old_port))
        self.append_log(f"串口扫描完成：发现 {len(ports)} 个端口")

    def _on_toggle_connect(self) -> None:
        if self._worker is not None:
            self._disconnect_serial()
            return
        port = self.cmb_port.currentData()
        if not port:
            QMessageBox.warning(self, "未选择端口", "请将 USB 数据线接到 STM32 的 J18 接口，刷新并选择对应端口。")
            return
        self._connect_serial(str(port))

    def _connect_serial(self, port: str) -> None:
        if self._worker is not None or self._closing:
            return
        self._stopping = False
        self.cmb_port.setEnabled(False)
        self.btn_refresh.setEnabled(False)
        self.btn_connect.setText("取消连接")
        self.lbl_sb_right.setText(f"正在连接 {port}")
        self.last_task_frame = None
        self.canvas.clear_trajectory()
        self._clear_status("连接中")
        worker = SerialWorker(port=port, baudrate=DEFAULT_BAUD, parent=self)
        worker.received_at.connect(self._on_received_at)
        worker.written_at.connect(self._on_written_at)
        worker.task_discarded.connect(self._on_task_discarded)
        worker.connection_changed.connect(self._on_connection_changed)
        worker.error_raised.connect(self.append_log)
        worker.finished.connect(self._on_worker_finished)
        self._worker = worker
        self.link_changed.emit()
        worker.start()

    def _disconnect_serial(self) -> None:
        self._poll_timer.stop()
        self._lose_control("连接断开，平台可能已运动")
        self._clear_status("未连接")
        if self._worker is not None and not self._stopping:
            self._stopping = True
            self.btn_connect.setEnabled(False)
            self.btn_connect.setText("正在断开")
            self._worker.stop_worker(send_stop=True)

    @Slot()
    def _on_worker_finished(self) -> None:
        if self.sender() is not self._worker:
            return
        self._worker.deleteLater()
        self._worker = None
        self._stopping = False
        self.cmb_port.setEnabled(True)
        self.btn_refresh.setEnabled(True)
        self.btn_connect.setEnabled(True)
        self.link_changed.emit()
        if self._closing:
            QTimer.singleShot(0, self.close)

    @Slot(bool, str)
    def _on_connection_changed(self, connected: bool, message: str) -> None:
        if self.sender() is not None and self.sender() is not self._worker:
            return
        if connected and self._stopping:
            return
        self._direct_writes.clear()
        self._direct_acks.clear()
        self._stage_after = self._next_ext_probe = 0.0
        self._need_new_f1 = True
        self.control.reset()
        self.append_log(message)
        if connected:
            self.btn_connect.setText("断开连接")
            self.btn_connect.setObjectName("DangerBtn")
            self._clear_status("等待状态")
            self.lbl_sb_right.setText(f"串口：{message}")
            self._status_timer.start()
            self.cmd_query_status(silent=True)
            if self.chk_auto_poll.isChecked():
                self._poll_timer.start()
        else:
            self._poll_timer.stop()
            self._lose_control("连接断开，平台可能已运动")
            self._clear_status("未连接")
            self.canvas.clear_plan()
            self.btn_connect.setText("连接下位机")
            self.btn_connect.setObjectName("PrimaryBtn")
            self.lbl_sb_right.setText("串口：未连接")
        self.btn_connect.style().unpolish(self.btn_connect)
        self.btn_connect.style().polish(self.btn_connect)

    def _on_auto_poll_toggled(self, checked: bool) -> None:
        if checked and self._worker is not None and self._worker.is_connected():
            if not self._status_timer.isActive():
                self._status_timer.start()
            self._poll_timer.start()
        else:
            self._poll_timer.stop()
            self._lose_control()
            if self._curr_x is not None and not checked:
                self._mark_snapshot()
            else:
                self._invalidate_stage_status()

    @property
    def stage_status(self) -> ExtendedPlatformStatus | None:
        """Fresh, actively polled status required to release a buffered drawing."""
        if (
            self._stage_status is None or self._stopping or self._worker is None
            or not self._worker.is_connected() or not self.chk_auto_poll.isChecked()
            or time.monotonic() >= self._stage_deadline
        ):
            return None
        return self._stage_status

    def _invalidate_stage_status(self, *, interrupted=True):
        self._ext_timer.stop()
        self.monitor.clear_extended()
        had_status = self._stage_status is not None
        self._stage_status = None
        if interrupted:
            self.disarm_requested.emit()
            self._mark_uncertain("扩展状态 F1 失效")
        if had_status:
            self.stage_status_changed.emit()

    def _clear_status(self, reason: str) -> None:
        self._status_timer.stop()
        self._curr_x = self._curr_y = None
        self._curr_status = self._curr_error = None
        self.monitor.reset(reason)
        self.btn_use_curr.setEnabled(False)
        self.canvas.invalidate_position()
        # 首次连接仅初始化显示，已离线入队的命令继续等握手和回零。
        self._invalidate_stage_status(interrupted=self._stage_status is not None or self.active_task is not None)
        self.link_changed.emit()

    def _mark_snapshot(self):
        self._status_timer.stop()
        self._invalidate_stage_status()
        self.monitor.snapshot()
        self.btn_use_curr.setEnabled(False)
        self.canvas.mark_snapshot()
        self.link_changed.emit()

    def _on_status_timeout(self) -> None:
        if not self.chk_auto_poll.isChecked() and self._curr_x is not None:
            self._mark_snapshot()
            return
        self._lose_control()
        self._clear_status("未收到状态")
        self.append_log("未收到有效的平台状态，请检查端口和下位机")

    @property
    def online(self):
        return (self._worker is not None and self._worker.is_connected() and not self._stopping
                and self._curr_x is not None and not self.canvas.snapshot and self.chk_auto_poll.isChecked())

    @property
    def control_status(self):
        return self.control.status

    @property
    def motion_state(self) -> MotionState:
        st, info = self.stage_status, self.control_status
        if (self.unresolved or (st and (st.error or st.status == PlatformStatus.ERROR))
                or (info and (info.platform_mode == 7 or 3 in (info.x_mode, info.y_mode)))):
            return MotionState.ERROR
        if self.active_task:
            return MotionState.WAIT_ACK if self.active_task.state == "等待回执" else MotionState.RUNNING
        if self._direct_writes or self._direct_acks:
            return MotionState.WAIT_ACK
        if not self.online or not st or not info:
            return MotionState.NOT_READY
        if (info.platform_mode == F3_RESERVED_MODE or st.flags & F1_RESERVED_FLAG
                or st.status == PlatformStatus.FENCE_BLOCKED):
            return MotionState.NOT_READY
        if info.task_state == 1 or info.platform_mode or not stationary(st):
            return MotionState.RUNNING
        return MotionState.NOT_READY if self.path_block_reason() else MotionState.IDLE

    def _motion_block(self, cmd):
        if self.unresolved:
            return "请先核实上次任务"
        if not self.online:
            return "请连接 J18 并开启自动轮询"
        if self.active_task:
            return f"{self.active_task.label} {self.active_task.state}"
        if self._direct_writes or self._direct_acks:
            return "等待指令写出和回执"
        info, st = self.control_status, self.stage_status
        if not info:
            return "等待设备任务状态 F3 v2"
        if st is None or self._need_new_f1:
            return "等待新的扩展状态 F1"
        if self._queue_pending:
            if (cmd in CONFIG
                    or (cmd == CommandType.HOME and st.homed and not st.limit_mask)
                    or (cmd == CommandType.CLEAR_ERROR and not st.error and not st.flags & 2
                        and st.status != PlatformStatus.ERROR and info.platform_mode != 7
                        and 3 not in (info.x_mode, info.y_mode))):
                return "队列有待发任务，请先处理队列"
        if cmd == CommandType.SUBMIT_TASK and self.control.next_task_id() is None:
            return "设备会话的任务编号已用尽"
        return motion_block(cmd, st, info)

    def path_block_reason(self):
        return self._motion_block(CommandType.SUBMIT_TASK)

    def move_block_reason(self, relative=False):
        return self._motion_block(CommandType.MOVE_REL if relative else CommandType.MOVE_ABS)

    def set_queue_pending(self, pending: bool) -> None:
        """仅改变手动操作权限。队列的实际提交仍须通过实时运动准入。"""
        if self._queue_pending != bool(pending):
            self._queue_pending = bool(pending)
            self._refresh_controls()

    def _refresh_controls(self):
        self.control_bar.refresh()
        for button in self._preview_controls:
            button.setEnabled(self.active_task is None and self.unresolved is None)
        for button, command in self._motion_buttons.items():
            if self.queue_input_enabled and command in TASK_COMMANDS:
                button.setEnabled(True)
                button.setToolTip("添加到任务队列，平台就绪后按顺序执行")
                continue
            reason = self._motion_block(command)
            button.setEnabled(not reason)
            button.setToolTip(reason)
        self.advanced.set_permissions(not self._motion_block(CommandType.SET_MOTION_CFG))

    def _control_changed(self):
        self._refresh_controls()
        self.control_changed.emit()

    def _lose_control(self, reason="任务状态失效，请核实平台"):
        self.control.invalidate()
        self._need_new_f1 = True
        self.disarm_requested.emit()
        self._mark_uncertain(reason)
        self._control_changed()

    def _on_auto_poll_tick(self) -> None:
        if not self._worker or not self._worker.is_connected() or self._stopping:
            return
        now = time.monotonic()
        c = self.control
        while self._direct_acks and now - self._direct_acks[0][1] >= FRESH_SECONDS:
            command, _ = self._direct_acks.popleft()
            self.append_log(f"指令 0x{command:02X} 回执超时，等待新状态，不重发")
            self._invalidate_stage_status()
        if c.last and c.deadline and now >= c.deadline:
            self.append_log("F3 任务状态已过期，重新同步")
            self._lose_control()
        if now >= c.next_poll:
            request = c.next_id()
            if self._worker.send_bytes(CommandBuilder.query_control(request)):
                c.poll_sent(request, now)
        extended = self.stage_status is not None
        if extended or now >= self._next_ext_probe:
            self._worker.send_bytes(CommandBuilder.query_ext_status())
            self._next_ext_probe = 0.0 if extended else now + 1.0
        else:
            self._worker.send_bytes(CommandBuilder.query_status())

    def _receive_control(self, payload: bytes, arrival: float):
        if not self.chk_auto_poll.isChecked():
            return
        try:
            info = parse_control_payload(payload)
        except ValueError as exc:
            self.append_log(f"忽略无效 F3 · {exc}")
            return
        old, task = self.control.last, self.active_task
        resync = self.control_status is None
        request = task.request_id if task and self._task_timer.isActive() else None
        if not self.control.consume(info, arrival, request):
            return
        # 相邻事件的系统时钟可能完全相同，必须按收到事件的顺序等下一帧 F1。
        if (resync or info.result or old.platform_mode == F3_RESERVED_MODE
                or (old.session_id, old.task_id, old.task_state) !=
                (info.session_id, info.task_id, info.task_state)):
            self._need_new_f1 = True
            self._stage_after = max(self._stage_after, arrival)
        if old and old.session_id != info.session_id:
            self.disarm_requested.emit()
            self._direct_acks.clear()
            self._mark_uncertain("设备已重启，旧会话的任务结果未知")
            self.append_log("设备会话已变化，请重新核对平台和任务")
        if info.platform_mode == F3_RESERVED_MODE:
            self.disarm_requested.emit()
            self._mark_uncertain("设备报告旧版平台状态，实际位置待核实")
            self._control_changed()
            return
        if info.platform_mode == 7 or 3 in (info.x_mode, info.y_mode):
            self.disarm_requested.emit()
            if self.active_task and self.active_task.is_move:
                self._mark_uncertain("点位运动中平台或轴故障，实际位置待核实")
        if info.command == CommandType.SUBMIT_TASK:
            self.monitor.show_ack(info.command, info.result)
            if info.result:
                detail = TASK_ACK_LABELS.get(info.result, "未知错误")
                self._task_update("拒收", f"{detail} · F3 结果 0x{info.result:02X}")
            elif info.task_id != task.task_id or not info.task_state:
                self._mark_uncertain("受理回执的任务编号或状态不符")
            else:
                self._task_update("执行中", "F3 已受理")
                self._check_task()
        else:
            self._check_task()
        self._control_changed()

    def submit_move(self, x: float, y: float, speed: int, *, relative=False,
                    desc="点位运动") -> MotionTask | None:
        """使用最新 F1 计算点位终点。02/03 没有板端任务号，单独核对 F2 和后续 F1。"""
        block = self.move_block_reason(relative)
        info, st = self.control_status, self.stage_status
        if block or not info or not st:
            self.append_log(f"未提交 {desc} · {block or '平台状态已过期'}")
            return None
        try:
            target = move_endpoint(st, x, y, speed, relative=relative)
        except ValueError as exc:
            self.append_log(f"未提交 {desc} · {exc}")
            return None
        frame = (CommandBuilder.move_rel if relative else CommandBuilder.move_abs)(x, y, speed)
        if not self._send_frame(frame, desc, transaction=True):
            return None
        self._task_written_at = None
        self.last_task_frame = frame
        self.active_task = task = MotionTask(info.session_id, None, None, None, frame, move_target=target)
        self._move_position = (st.x, st.y)
        self.canvas.set_target(*target)
        self._invalidate_stage_status(interrupted=False)
        self._next_ext_probe = 0.0
        self._control_changed()
        return task

    def submit_path(self, path: MotionPath, desc: str) -> MotionTask | None:
        """手动插补与识别队列使用同一入口，整条路径只占用一个编号和一次写入。"""
        block = self.path_block_reason()
        if block or not isinstance(path, MotionPath):
            self.append_log(f"未提交 {desc} · {block or '路径无效'}")
            return None
        info = self.control_status
        task_id = self.control.next_task_id()
        if info is None or task_id is None:
            return None
        request = self.control.next_id()
        try:
            frame = CommandBuilder.submit_task(info.session_id, request, task_id, path)
        except ValueError as exc:
            self.append_log(f"路径无效 · {exc}")
            return None
        if not self._send_frame(frame, f"任务 #{task_id} · {desc}", transaction=True):
            return None
        self.control.task_numbers[info.session_id] = task_id
        self._task_written_at = None
        self.last_task_frame = frame
        self.canvas.set_path(path)
        self.active_task = task = MotionTask(info.session_id, request, task_id, path, frame)
        self._control_changed()
        return task

    def _task_update(self, state: str, detail: str):
        task = self.active_task or self.unresolved
        if not task or (task.state, task.detail) == (state, detail):
            return
        self._task_timer.stop()
        previous = task.state
        task.state, task.detail = state, detail
        if state != "执行中":
            self._move_progress.stop()
            self.active_task = None
            self.unresolved = task if state == "待核实" else None
            if state != "已完成" or previous == "待核实":
                self.disarm_requested.emit()
        if state in ("拒收", "故障", "已中断"):
            self.canvas.clear_plan()
        if state != previous:
            self.append_log(f"{task.label} {state} · {detail}")
        # 先释放调度位置再通知队列，允许完成后同步提交下一条路径。
        self.task_changed.emit(task)
        self._refresh_controls()

    def _mark_uncertain(self, reason: str):
        if self.active_task:
            self._task_update("待核实", reason)

    def _on_task_timeout(self):
        # A still-valid idle snapshot may predate the write. Never use it for manual release.
        self._lose_control("回执超时，平台可能已运动，未重发")

    def _on_move_stalled(self):
        if self.active_task and self.active_task.is_move and self.active_task.state == "执行中":
            self._lose_control("点位反馈持续无进展，请核实实际位置，未重发")

    def _move_ack(self, command: int, result: int, arrival: float) -> bool:
        task = self.active_task
        if (not task or not task.is_move or task.frame[1] != command
                or task.state != "等待回执" or not self._task_timer.isActive()
                or self._task_written_at is None or arrival < self._task_written_at):
            return False
        if (time.monotonic() - arrival >= FRESH_SECONDS
                or arrival - self._task_written_at >= self._task_timer.interval() / 1000):
            self._on_task_timeout()
            return False
        self._need_new_f1 = True
        self._stage_after = max(self._stage_after, arrival)
        if result == 0:
            x, y = task.endpoint
            self._move_progress.start()
            self._task_update("执行中", f"F2 已受理 · 等待停稳至 ({x:.2f}, {y:.2f}) mm")
        else:
            detail = f"F2 结果 0x{result:02X} · {ERROR_LABELS.get(result, '未知错误')}"
            # 固件遇到围栏时可能已经裁剪目标并开始运动。
            if result in (0x09, 0x0B):
                self._task_update("拒收", detail)
            else:
                self._lose_control(f"{detail}，平台可能已运动")
        return True

    def _check_move(self, task: MotionTask, info, *, new_stage: bool):
        # 无法用 F3 最近路径编号为点位对账，失联或超时后只允许人工核实。
        if task is not self.active_task:
            return
        if (info.session_id != task.session_id or info.task_state == 1
                or info.platform_mode not in (0, 1) or 3 in (info.x_mode, info.y_mode)):
            self._mark_uncertain("点位与设备反馈不一致，请核实实际位置")
            return
        st = self.stage_status
        if not new_stage or self._need_new_f1 or st is None:
            return
        if st.status not in (PlatformStatus.IDLE, PlatformStatus.MANUAL) or st.flags & 12:
            self._mark_uncertain("点位运动中出现其他运动或排队指令")
            return
        position = (st.x, st.y)
        if self._move_position != position:
            self._move_position = position
            self._move_progress.start()
        if st.ready and info.platform_mode == 0:
            if task.at_endpoint(st):
                self._task_update("已完成", "F1 已核对目标位置和双轴停稳")
            else:
                self._mark_uncertain("点位已停稳，但 F1 与预期终点不符")

    def _check_task(self, *, new_stage=False):
        task, info = self.active_task or self.unresolved, self.control_status
        if not task or not info or task.state == "等待回执":
            return
        if task.is_move:
            self._check_move(task, info, new_stage=new_stage)
            return
        if (info.session_id, info.task_id) != (task.session_id, task.task_id):
            self._mark_uncertain("会话或任务号不匹配")
            return
        if info.task_state in (3, 4):
            state = "已中断" if info.task_state == 3 else "故障"
            error = f" · {ERROR_LABELS.get(info.task_error, '未知错误')}" if info.task_error else ""
            self._task_update(state, f"F3 确认{state} · 结果 0x{info.task_error:02X}{error}")
        elif info.task_state == 1:
            if self.active_task:
                self._task_update("执行中", f"第 {info.segment}/{info.segments} 段 · {task.segment_label(info)}")
        elif info.task_state == 2:
            st = self.stage_status
            if not new_stage or self._need_new_f1 or not st:
                if self.active_task:
                    self._task_update("执行中", "等待 F1 核对终点")
                return
            if not st.ready or info.platform_mode or 3 in (info.x_mode, info.y_mode):
                self._mark_uncertain("F3 报告完成，但平台未就绪")
            elif not task.at_endpoint(st):
                self._mark_uncertain("F3 已完成，F1 终点不符")
            else:
                self._task_update("已完成", "F3 确认完成 · F1 已核对终点和停稳")

    def _stopped_for_review(self):
        st, info = self.stage_status, self.control_status
        return (self.online and not self._direct_writes and not self._direct_acks
                and not self._need_new_f1 and st and stationary(st, allow_fault=True)
                and info and info.task_state != 1 and info.platform_mode in (0, 7))

    def manual_reconcile(self):
        task = self.unresolved
        if not task:
            return
        if not self._stopped_for_review():
            QMessageBox.warning(self, "无法核实", "请先恢复实时轮询，确认平台停稳且无执行中或排队的运动。")
            return
        answer = QMessageBox.question(
            self, "人工核实未决任务",
            f"{task.label} · {task.detail}\n已在现场确认平台停稳，并核实本次任务的实际执行情况？\n"
            "确认后仅解除阻塞，保留人工核实记录。不会重发任务或恢复自动下发。",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        if answer == QMessageBox.Yes and task is self.unresolved and self._stopped_for_review():
            self._task_update("人工已核实", "已人工解除阻塞，未将任务判为自动完成")
            self._control_changed()

    def _send_frame(
        self, frame: bytes, desc: str, silent: bool = False, *, transaction: bool = False
    ) -> bool:
        if self._stopping or self._worker is None or not self._worker.is_connected():
            if not silent:
                self.append_log(f"未连接下位机，无法发送 {desc}")
            return False
        cmd = frame[1]
        if transaction != (cmd in TASK_COMMANDS):
            return False
        direct = not transaction and cmd not in QUERIES and cmd != CommandType.STOP
        if direct or transaction:
            block = self._motion_block(cmd)
            if block:
                self.append_log(f"{block}，已阻止 {desc}")
                return False
        ok = self._worker.send_bytes(frame)
        if ok:
            if cmd == CommandType.STOP:
                self._direct_writes.clear()
                self._direct_acks.clear()
            if cmd == CommandType.STOP or direct:
                self._direct_writes.append(frame)
                self._invalidate_stage_status(interrupted=cmd == CommandType.STOP)
                self._next_ext_probe = 0.0
                self._refresh_controls()
            if not silent:
                hex_s = f" | HEX: {frame.hex(' ').upper()}" if self.chk_show_hex.isChecked() else ""
                self.append_log(f"→ 已提交 {desc}{hex_s}")
        elif not silent:
            self.append_log(f"未能提交 {desc}，请检查连接和发送队列")
        return ok

    @Slot(float, bytes)
    def _on_written_at(self, written_at: float, raw: bytes) -> None:
        self._on_frame_written(raw, written_at=written_at)

    def _on_frame_written(self, raw: bytes, *, written_at=None) -> None:
        if self._stopping or (self.sender() is not None and self.sender() is not self._worker):
            return
        when = time.monotonic() if written_at is None else written_at
        if self._direct_writes and self._direct_writes[0] == raw:
            self._direct_writes.popleft()
            self._stage_after = max(self._stage_after, when)
            self._direct_acks.append((raw[1], self._stage_after))
        if self.active_task and self.active_task.frame == raw and self.active_task.state == "等待回执":
            self._task_written_at = when
            if self.active_task.is_move:
                self._stage_after = max(self._stage_after, when)
            self._task_timer.start()
        if self._direct_acks:
            self._refresh_controls()

    @Slot()
    def _on_task_discarded(self) -> None:
        if self.sender() is self._worker and self.active_task:
            self._task_update("已中断", "急停已取消排队的任务，未发送")

    @Slot(float, int, bytes, bytes)
    def _on_received_at(self, received_at: float, cmd: int, payload: bytes, raw: bytes) -> None:
        self._on_frame_received(cmd, payload, raw, received_at=received_at)

    def _on_frame_received(
        self, cmd: int, payload: bytes, raw: bytes, *, received_at: float | None = None
    ) -> None:
        if self._stopping or (self.sender() is not None and self.sender() is not self._worker):
            return
        arrival = time.monotonic() if received_at is None else received_at
        if cmd == CommandType.CONTROL_RESPONSE:
            self._receive_control(payload, arrival)
            return
        if cmd in (CommandType.STATUS_RESPONSE, CommandType.EXT_STATUS_RESPONSE):
            # Do not authorize a drawing from a delayed GUI notification.
            if self._direct_writes or arrival < self._stage_after:
                return
            if self.active_task and self.active_task.is_move and self._task_written_at is None:
                return
            remaining = STATUS_TIMEOUT_MS - (time.monotonic() - arrival) * 1000
            if remaining <= 0:
                self._invalidate_stage_status()
                return
            try:
                info = (parse_ext_status_payload(payload) if cmd == CommandType.EXT_STATUS_RESPONSE
                        else parse_status_payload(payload))
            except ValueError as exc:
                self._invalidate_stage_status()
                self.append_log(f"⚠ 状态帧解析异常：{exc}")
                return
            self.apply_status_info(info, received_at=arrival)
            if isinstance(info, ExtendedPlatformStatus) and self.chk_auto_poll.isChecked():
                was_homed = self._stage_status is not None and self._stage_status.homed
                self._need_new_f1 = False
                self._stage_status = info
                self._stage_deadline = arrival + STATUS_TIMEOUT_MS / 1000
                self._ext_timer.start(math.ceil(remaining))
                # 首次未回零及寻零期间的负限位属于正常流程，保留待发队列授权。
                homing = not info.homed and info.status in (PlatformStatus.IDLE, PlatformStatus.HOMING)
                lost_home = not info.homed and (was_homed or self.active_task is not None)
                if (info.error or lost_home or info.flags & 2
                        or (info.limit_mask and (not homing or info.limit_mask & 0x0A))
                        or info.status in (PlatformStatus.ERROR, PlatformStatus.FENCE_BLOCKED)
                        or info.flags & ~0x0B or bool(info.flags & 8) != bool(info.queue_used)):
                    self.disarm_requested.emit()
                    self._mark_uncertain("平台异常、限位或回零状态失效")
                self._check_task(new_stage=True)
                self.stage_status_changed.emit()
            elif info.error or info.status in (PlatformStatus.ERROR, PlatformStatus.FENCE_BLOCKED):
                # 02/03 发出后旧 F1 已作废，在新 F1 到达前仍必须处理基本状态报告的故障。
                self._invalidate_stage_status()
            elif (self._stage_status is not None and self._stage_status.ready
                  and info.status != PlatformStatus.IDLE):
                self._invalidate_stage_status(interrupted=False)
            elif self.chk_auto_poll.isChecked():
                self._refresh_controls()
        elif cmd == int(CommandType.ACK_RESPONSE):
            try:
                acked_cmd, err = parse_ack_payload(payload)
            except ValueError:
                self.append_log("回执格式无效，已忽略")
                return
            if acked_cmd in MOVES:
                if self._move_ack(acked_cmd, err, arrival):
                    self.monitor.show_ack(acked_cmd, err)
                return
            if acked_cmd in (CommandType.QUERY_CONTROL, CommandType.SUBMIT_TASK, 0x08, 0x0D, 0x0F, 0x10):
                return  # 仅匹配 F3，旧版回执不得确认任务。
            if self._direct_acks and self._direct_acks[0][0] == acked_cmd:
                self._direct_acks.popleft()
                self._need_new_f1 = True
                self._stage_after = max(self._stage_after, arrival)
                if err:
                    self.disarm_requested.emit()
                self._refresh_controls()
            self.monitor.show_ack(acked_cmd, err)
            if err != 0:
                err_txt = ERROR_LABELS.get(err, f"0x{err:02X}")
                if acked_cmd == CommandType.HOME:
                    self.append_log(f"回零拒收 0x{err:02X} {err_txt}")
                else:
                    self.append_log(f"⚠ 下位机回执异常 (CMD=0x{acked_cmd:02X})：{err_txt}")
            elif self.chk_show_hex.isChecked():
                self.append_log(f"← ACK CMD=0x{acked_cmd:02X} OK | HEX: {raw.hex(' ').upper()}")
            else:
                self.append_log(f"← 下位机已接受 CMD=0x{acked_cmd:02X}")

    def apply_status_info(self, info: PlatformStatusInfo, *, received_at: float | None = None) -> None:
        if not math.isfinite(info.x) or not math.isfinite(info.y):
            self.append_log("忽略无效的平台坐标")
            return
        automatic = self.chk_auto_poll.isChecked()
        if automatic and self._worker is not None:
            self._status_timer.start()
        first_status = self._curr_x is None or self.canvas.snapshot
        self.btn_use_curr.setEnabled(automatic)
        # 已受理的回零也可能在后续阶段失败。每次故障只记录一次，避免轮询刷屏。
        if info.error != self._curr_error and info.error in HOME_ERROR_LABELS:
            self.append_log(f"回零故障 0x{info.error:02X} {info.error_text}")
        self._curr_x = info.x
        self._curr_y = info.y
        self._curr_status = info.status
        self._curr_error = info.error

        self.monitor.show_status(info, time.monotonic() if received_at is None else received_at, automatic)
        self.canvas.update_position(info.x, info.y)
        if not automatic:
            self._mark_snapshot()
        elif first_status:
            self.link_changed.emit()

    # -----------------------------------------------------------------------
    # 基础控制与插补指令
    # -----------------------------------------------------------------------
    def cmd_home(self) -> None:
        if self._send_frame(CommandBuilder.home(), "回零 (CMD_HOME 0x01)"):
            self.canvas.set_target(0.0, 0.0)

    def cmd_stop(self) -> None:
        self.stop_requested.emit()
        if self._send_frame(CommandBuilder.stop(), "紧急停止 (CMD_STOP 0x06)"):
            self.canvas.clear_plan()
        self._lose_control("已请求急停，请确认设备任务结果")

    def cmd_clear_error(self) -> None:
        self._send_frame(CommandBuilder.clear_error(), "清除故障 (CMD_CLEAR_ERROR 0x0B)")

    def cmd_query_status(self, silent: bool = False) -> None:
        queued = self._send_frame(CommandBuilder.query_status(), "查询状态 (CMD_QUERY_STATUS 0x07)", silent=silent)
        if queued and not self._status_timer.isActive():
            self._status_timer.start()

    def cmd_move_abs(self) -> None:
        x = float(self.spn_abs_x.value())
        y = float(self.spn_abs_y.value())
        spd = int(self.spn_abs_spd.value())
        self._manual_move(x, y, spd)

    def cmd_move_rel(self) -> None:
        dx = float(self.spn_rel_dx.value())
        dy = float(self.spn_rel_dy.value())
        spd = int(self.spn_rel_spd.value())
        self._manual_move(dx, dy, spd, relative=True)

    def _manual_move(self, x, y, speed, *, relative=False):
        name = "相对运动 Δ" if relative else "绝对运动 → "
        desc = f"{name}({x:.2f}, {y:.2f}) mm @ {speed} mm/s"
        self.submit_move(x, y, speed, relative=relative, desc=desc)

    def _on_line_use_current_start(self) -> None:
        if self._curr_x is None or not self.btn_use_curr.isEnabled():
            return
        if not (0 <= self._curr_x <= 200 and 0 <= self._curr_y <= 200):
            self.append_log("当前位置超出起点输入范围，未修改起点")
            return
        # One pulse is 0.000625 mm. Rounding feedback to 0.01 mm can add a move.
        for field, value in ((self.spn_line_x1, self._curr_x), (self.spn_line_y1, self._curr_y)):
            field.setDecimals(6)
            field.setValue(value)

    def _on_preview_line(self) -> None:
        if not self.active_task and not self.unresolved:
            self._line_request(preview=True)

    def cmd_line_interp(self) -> None:
        self._line_request(preview=False)

    def _line_request(self, *, preview: bool) -> None:
        x1 = float(self.spn_line_x1.value())
        y1 = float(self.spn_line_y1.value())
        x2 = float(self.spn_line_x2.value())
        y2 = float(self.spn_line_y2.value())
        spd = int(self.spn_line_spd.value())
        try:
            path = MotionPath.line(x1, y1, x2, y2, spd)
        except ValueError as exc:
            self.append_log(str(exc))
            if preview:
                self.canvas.clear_plan()
            return
        if preview:
            self.canvas.set_path(path)
            return
        self._manual_path(path, f"点位到 ({x1:.6f}, {y1:.6f}) → 直线插补至 ({x2:.2f}, {y2:.2f}) mm @ {spd} mm/s")

    def _on_preview_arc(self) -> None:
        if not self.active_task and not self.unresolved:
            self._arc_request(preview=True)

    def cmd_arc_interp(self) -> None:
        self._arc_request(preview=False)

    def _arc_request(self, *, preview: bool) -> None:
        xc = float(self.spn_arc_xc.value())
        yc = float(self.spn_arc_yc.value())
        r = float(self.spn_arc_r.value())
        a0 = float(self.spn_arc_a0.value())
        a1 = float(self.spn_arc_a1.value())
        cw = bool(self.cmb_arc_dir.currentData())
        spd = int(self.spn_arc_spd.value())
        dir_txt = "顺时针" if cw else "逆时针"
        try:
            path = MotionPath.arc(xc, yc, r, a0, a1, cw, spd)
        except ValueError as exc:
            self.append_log(str(exc))
            if preview:
                self.canvas.clear_plan()
            return
        if preview:
            self.canvas.set_path(path)
            return
        self._manual_path(
            path, f"点位到起点 → 圆弧插补 圆心({xc:.1f},{yc:.1f}) R={r:.1f}mm "
                  f"[{a0:.1f}°→{a1:.1f}°] {dir_txt} @ {spd} mm/s",
        )

    def _manual_path(self, path: MotionPath, desc: str):
        self.submit_path(path, desc)

    @Slot(str)
    def append_log(self, msg: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.txt_log.appendPlainText(f"[{ts}] {msg}")

    def closeEvent(self, event) -> None:
        if self._worker is not None:
            self._closing = True
            self._disconnect_serial()
            event.ignore()
            return
        event.accept()
