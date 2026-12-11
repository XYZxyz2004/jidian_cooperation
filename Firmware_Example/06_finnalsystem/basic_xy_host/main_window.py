"""基于 PySide6 的基础 XY 工作台上位机主窗口。

复现 04_XY_Platform_Motion_Control 上位机全部基础功能：
- STM32 USB-CDC 串口连接 / 定时状态轮询 (0x07 -> 0xF0)
- 回零 (0x01) / 紧急停止 (0x06) / 故障清除 (0x0B)
- 绝对运动 (0x02) / 相对运动 (0x03)
- 直线插补 (0x04) / 圆弧插补 (0x05)
- 1:1 等比例实时 XY 位置轨迹画布与通信协议日志
"""
from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QFont, QKeySequence, QShortcut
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
    QSizePolicy,
    QSpinBox,
    QStatusBar,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from .protocol import (
    CommandBuilder,
    CommandType,
    ERROR_LABELS,
    PlatformStatus,
    PlatformStatusInfo,
    parse_ack_payload,
    parse_status_payload,
)
from .serial_comm import SerialWorker, list_serial_ports
from .xy_canvas import XYCanvasWidget

STATUS_POLL_MS = 50
DEFAULT_BAUD = 115200


def build_basic_stylesheet() -> str:
    return """
    QMainWindow, QWidget {
        background-color: #0b1018;
        color: #e2e8f0;
        font-family: "Microsoft YaHei UI", "Segoe UI", sans-serif;
        font-size: 12px;
    }
    QGroupBox {
        background-color: #121a26;
        border: 1px solid #243247;
        border-radius: 7px;
        margin-top: 10px;
        padding: 10px 8px 8px 8px;
        font-weight: 600;
        color: #93c5fd;
    }
    QGroupBox::title {
        subcontrol-origin: margin;
        left: 10px;
        padding: 0 5px;
    }
    QPushButton {
        background-color: #1e293b;
        color: #f1f5f9;
        border: 1px solid #334155;
        border-radius: 5px;
        padding: 6px 10px;
        font-weight: 600;
    }
    QPushButton:hover {
        background-color: #29384e;
        border-color: #475569;
    }
    QPushButton:pressed {
        background-color: #162030;
    }
    QPushButton#PrimaryBtn {
        background-color: #2563eb;
        border-color: #3b82f6;
        color: #ffffff;
    }
    QPushButton#PrimaryBtn:hover {
        background-color: #1d4ed8;
    }
    QPushButton#DangerBtn {
        background-color: #dc2626;
        border-color: #ef4444;
        color: #ffffff;
    }
    QPushButton#DangerBtn:hover {
        background-color: #b91c1c;
    }
    QPushButton#SuccessBtn {
        background-color: #059669;
        border-color: #10b981;
        color: #ffffff;
    }
    QPushButton#SuccessBtn:hover {
        background-color: #047857;
    }
    QComboBox, QSpinBox, QDoubleSpinBox {
        background-color: #0d1420;
        color: #f8fafc;
        border: 1px solid #2c3d55;
        border-radius: 4px;
        padding: 4px 6px;
    }
    QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {
        border-color: #3b82f6;
    }
    QPlainTextEdit {
        background-color: #090e16;
        color: #cbd5e1;
        border: 1px solid #243247;
        border-radius: 5px;
        font-family: "Consolas", "Courier New", monospace;
        font-size: 11px;
    }
    QTabWidget::pane {
        border: 1px solid #243247;
        border-radius: 5px;
        background-color: #101722;
    }
    QTabBar::tab {
        background-color: #0f1622;
        color: #94a3b8;
        border: 1px solid #243247;
        padding: 6px 12px;
        border-top-left-radius: 4px;
        border-top-right-radius: 4px;
    }
    QTabBar::tab:selected {
        background-color: #1b283b;
        color: #ffffff;
        border-bottom-color: #3b82f6;
    }
    QCheckBox::indicator {
        width: 14px;
        height: 14px;
        border-radius: 3px;
        border: 1px solid #475569;
        background-color: #0d1420;
    }
    QCheckBox::indicator:checked {
        background-color: #2563eb;
        border-color: #60a5fa;
    }
    QGroupBox QLabel, QGroupBox QCheckBox {
        background-color: transparent;
    }
    QStatusBar {
        background-color: #0d1420;
        color: #94a3b8;
        border-top: 1px solid #1e293b;
    }
    """


class BasicXYMainWindow(QMainWindow):
    """基础版 XY 工作台 PySide6 上位机（不含姿态传感器，专注基础运动控制）。"""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("XY 平台基础运动控制上位机 (PySide6)")
        self.resize(1320, 820)
        self.setMinimumSize(1080, 700)

        self._worker: Optional[SerialWorker] = None
        self._curr_x: float = 0.0
        self._curr_y: float = 0.0
        self._curr_status: int = int(PlatformStatus.IDLE)
        self._curr_error: int = 0

        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(STATUS_POLL_MS)
        self._poll_timer.timeout.connect(self._on_auto_poll_tick)

        self._build_ui()
        self._bind_shortcuts()
        self._refresh_ports()
        self.append_log("上位机已就绪（兼容 04 原版与 06 升级版 STM32 固件，协议帧 0xAA..0xFF）。")

    # -----------------------------------------------------------------------
    # UI 构建
    # -----------------------------------------------------------------------
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setContentsMargins(10, 8, 10, 8)
        root.setSpacing(10)

        root.addWidget(self._build_left_panel(), 0)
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
        panel.setFixedWidth(392)
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)

        lay.addWidget(self._build_connection_group())
        lay.addWidget(self._build_status_group())
        lay.addWidget(self._build_basic_control_group())
        lay.addWidget(self._build_motion_tabs(), 1)
        return panel

    def _build_connection_group(self) -> QGroupBox:
        g = QGroupBox("STM32 串口连接 (USB-CDC)")
        lay = QGridLayout(g)
        lay.setSpacing(6)

        self.cmb_port = self._make_compact_combo(260)
        btn_refresh = QPushButton("刷新")
        btn_refresh.setFixedWidth(56)
        btn_refresh.clicked.connect(self._refresh_ports)

        self.btn_connect = QPushButton("连接下位机")
        self.btn_connect.setObjectName("PrimaryBtn")
        self.btn_connect.clicked.connect(self._on_toggle_connect)

        self.chk_auto_poll = QCheckBox("自动轮询状态 (50ms)")
        self.chk_auto_poll.setChecked(True)
        self.chk_auto_poll.toggled.connect(self._on_auto_poll_toggled)

        lay.addWidget(QLabel("端口:"), 0, 0)
        lay.addWidget(self.cmb_port, 0, 1)
        lay.addWidget(btn_refresh, 0, 2)
        lay.addWidget(self.btn_connect, 1, 0, 1, 2)
        lay.addWidget(self.chk_auto_poll, 1, 2)
        lay.setColumnStretch(1, 1)
        return g

    def _build_status_group(self) -> QGroupBox:
        g = QGroupBox("平台实时状态")
        lay = QVBoxLayout(g)
        lay.setSpacing(6)

        top = QHBoxLayout()
        self.lbl_conn_badge = QLabel("● 离线")
        self.lbl_conn_badge.setStyleSheet("color: #ef4444; font-weight: 700;")
        self.lbl_state_badge = QLabel("状态：空闲就绪")
        self.lbl_state_badge.setStyleSheet("color: #38bdf8; font-weight: 700;")
        self.lbl_err_badge = QLabel("故障：正常")
        self.lbl_err_badge.setStyleSheet("color: #94a3b8;")
        top.addWidget(self.lbl_conn_badge)
        top.addStretch(1)
        top.addWidget(self.lbl_state_badge)
        top.addStretch(1)
        top.addWidget(self.lbl_err_badge)
        lay.addLayout(top)

        coords = QHBoxLayout()
        coords.setSpacing(8)
        self.lbl_x_val = self._make_coord_card("X 坐标 (mm)", "0.00", "#38bdf8", coords)
        self.lbl_y_val = self._make_coord_card("Y 坐标 (mm)", "0.00", "#f59e0b", coords)
        lay.addLayout(coords)
        return g

    @staticmethod
    def _make_coord_card(title: str, init_val: str, accent: str, parent_layout: QHBoxLayout) -> QLabel:
        box = QWidget()
        box.setStyleSheet(
            f"background-color: #0b121e; border: 1px solid #243247; "
            f"border-left: 3px solid {accent}; border-radius: 5px;"
        )
        v = QVBoxLayout(box)
        v.setContentsMargins(10, 6, 10, 6)
        v.setSpacing(2)
        lbl_t = QLabel(title)
        lbl_t.setStyleSheet("color: #94a3b8; font-size: 11px; border: none;")
        lbl_v = QLabel(init_val)
        lbl_v.setFont(QFont("Consolas", 16, QFont.Bold))
        lbl_v.setStyleSheet("color: #f8fafc; border: none;")
        v.addWidget(lbl_t)
        v.addWidget(lbl_v)
        parent_layout.addWidget(box, 1)
        return lbl_v

    def _build_basic_control_group(self) -> QGroupBox:
        g = QGroupBox("基础控制")
        grid = QGridLayout(g)
        grid.setSpacing(6)

        btn_home = QPushButton("回零 (H)")
        btn_home.setObjectName("PrimaryBtn")
        btn_home.setMinimumHeight(36)
        btn_home.clicked.connect(self.cmd_home)

        btn_stop = QPushButton("紧急停止 (ESC)")
        btn_stop.setObjectName("DangerBtn")
        btn_stop.setMinimumHeight(36)
        btn_stop.clicked.connect(self.cmd_stop)

        btn_clear_err = QPushButton("清除故障 (0x0B)")
        btn_clear_err.clicked.connect(self.cmd_clear_error)

        btn_query = QPushButton("查询状态 (0x07)")
        btn_query.clicked.connect(self.cmd_query_status)

        grid.addWidget(btn_home, 0, 0)
        grid.addWidget(btn_stop, 0, 1)
        grid.addWidget(btn_clear_err, 1, 0)
        grid.addWidget(btn_query, 1, 1)
        return g

    def _build_motion_tabs(self) -> QTabWidget:
        tabs = QTabWidget()
        tabs.addTab(self._build_tab_move(), "绝对 / 相对运动")
        tabs.addTab(self._build_tab_line(), "直线插补")
        tabs.addTab(self._build_tab_arc(), "圆弧插补")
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
        btn_use_curr = QPushButton("起点设为当前位置")
        btn_use_curr.clicked.connect(self._on_line_use_current_start)
        btn_prev = QPushButton("在画布预览")
        btn_prev.clicked.connect(self._on_preview_line)
        row_aux.addWidget(btn_use_curr)
        row_aux.addWidget(btn_prev)
        lay.addLayout(row_aux)

        btn_exec = QPushButton("执行直线插补 (CMD 0x04)")
        btn_exec.setObjectName("PrimaryBtn")
        btn_exec.setMinimumHeight(36)
        btn_exec.clicked.connect(self.cmd_line_interp)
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
        btn_exec = QPushButton("执行圆弧插补 (CMD 0x05)")
        btn_exec.setObjectName("PrimaryBtn")
        btn_exec.setMinimumHeight(34)
        btn_exec.clicked.connect(self.cmd_arc_interp)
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

        # XY 实时坐标与轨迹区
        g_plot = QGroupBox("XY 平台实时位置与运动轨迹")
        pl = QVBoxLayout(g_plot)
        pl.setContentsMargins(8, 12, 8, 8)
        pl.setSpacing(6)
        self.canvas = XYCanvasWidget()
        self.canvas.mouse_coord_moved.connect(
            lambda x, y: self.lbl_mouse_coord.setText(f"光标坐标: ({x:.1f}, {y:.1f}) mm")
        )
        pl.addWidget(self.canvas, 1)

        bar = QHBoxLayout()
        self.lbl_mouse_coord = QLabel("光标坐标: (--, --) mm")
        self.lbl_mouse_coord.setStyleSheet("color: #94a3b8; font-family: Consolas;")
        btn_clear_trail = QPushButton("清除轨迹与预览")
        btn_clear_trail.clicked.connect(self.canvas.clear_trajectory)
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
        QShortcut(QKeySequence("H"), self).activated.connect(self.cmd_home)
        QShortcut(QKeySequence("Escape"), self).activated.connect(self.cmd_stop)

    # -----------------------------------------------------------------------
    # 串口管理与轮询
    # -----------------------------------------------------------------------
    def _refresh_ports(self) -> None:
        self.cmb_port.clear()
        ports = list_serial_ports()
        if not ports:
            self.cmb_port.addItem("未检测到串口", "")
        else:
            for dev, label in ports:
                self.cmb_port.addItem(label, dev)
        self.append_log(f"串口扫描完成：发现 {len(ports)} 个端口")

    def _on_toggle_connect(self) -> None:
        if self._worker is not None and self._worker.is_connected():
            self._disconnect_serial()
            return
        port = self.cmb_port.currentData()
        if not port:
            QMessageBox.warning(self, "未选择端口", "请先接入 STM32 USB-CDC 线并点击『刷新』！")
            return
        self._connect_serial(str(port))

    def _connect_serial(self, port: str) -> None:
        self._disconnect_serial()
        worker = SerialWorker(port=port, baudrate=DEFAULT_BAUD, parent=self)
        worker.frame_received.connect(self._on_frame_received)
        worker.connection_changed.connect(self._on_connection_changed)
        worker.error_raised.connect(lambda msg: self.append_log(f"⚠ {msg}"))
        self._worker = worker
        worker.start()

    def _disconnect_serial(self) -> None:
        self._poll_timer.stop()
        if self._worker is not None:
            self._worker.stop_worker()
            self._worker = None

    def _on_connection_changed(self, connected: bool, message: str) -> None:
        self.append_log(message)
        if connected:
            self.btn_connect.setText("断开连接")
            self.btn_connect.setObjectName("DangerBtn")
            self.lbl_conn_badge.setText("● 在线")
            self.lbl_conn_badge.setStyleSheet("color: #22c55e; font-weight: 700;")
            self.lbl_sb_right.setText(f"串口：{message}")
            self.cmd_query_status(silent=True)
            if self.chk_auto_poll.isChecked():
                self._poll_timer.start()
        else:
            self._poll_timer.stop()
            self.btn_connect.setText("连接下位机")
            self.btn_connect.setObjectName("PrimaryBtn")
            self.lbl_conn_badge.setText("● 离线")
            self.lbl_conn_badge.setStyleSheet("color: #ef4444; font-weight: 700;")
            self.lbl_sb_right.setText("串口：未连接")
        self.btn_connect.style().unpolish(self.btn_connect)
        self.btn_connect.style().polish(self.btn_connect)

    def _on_auto_poll_toggled(self, checked: bool) -> None:
        if checked and self._worker is not None and self._worker.is_connected():
            self._poll_timer.start()
        else:
            self._poll_timer.stop()

    def _on_auto_poll_tick(self) -> None:
        if self._worker is not None and self._worker.is_connected():
            self._worker.send_bytes(CommandBuilder.query_status())

    # -----------------------------------------------------------------------
    # 帧收发与状态更新
    # -----------------------------------------------------------------------
    def _send_frame(self, frame: bytes, desc: str, silent: bool = False) -> bool:
        if self._worker is None or not self._worker.is_connected():
            if not silent:
                self.append_log(f"⚠ 未连接下位机，无法发送：{desc}")
            return False
        ok = self._worker.send_bytes(frame)
        if ok and not silent:
            hex_s = f" | HEX: {frame.hex(' ').upper()}" if self.chk_show_hex.isChecked() else ""
            self.append_log(f"→ {desc}{hex_s}")
        return ok

    def _on_frame_received(self, cmd: int, payload: bytes, raw: bytes) -> None:
        if cmd == int(CommandType.STATUS_RESPONSE):
            try:
                info = parse_status_payload(payload)
            except ValueError as exc:
                self.append_log(f"⚠ 状态帧解析异常：{exc}")
                return
            self.apply_status_info(info)
        elif cmd == int(CommandType.ACK_RESPONSE):
            try:
                acked_cmd, err = parse_ack_payload(payload)
            except ValueError:
                return
            if err != 0:
                err_txt = ERROR_LABELS.get(err, f"0x{err:02X}")
                self.append_log(f"⚠ 下位机回执异常 (CMD=0x{acked_cmd:02X})：{err_txt}")
            elif self.chk_show_hex.isChecked():
                self.append_log(f"← ACK CMD=0x{acked_cmd:02X} OK | HEX: {raw.hex(' ').upper()}")

    def apply_status_info(self, info: PlatformStatusInfo) -> None:
        self._curr_x = info.x
        self._curr_y = info.y
        self._curr_status = info.status
        self._curr_error = info.error

        self.lbl_x_val.setText(f"{info.x:.2f}")
        self.lbl_y_val.setText(f"{info.y:.2f}")
        self.lbl_state_badge.setText(f"状态：{info.status_text}")
        if info.status == int(PlatformStatus.ERROR):
            self.lbl_state_badge.setStyleSheet("color: #ef4444; font-weight: 700;")
        elif info.status == int(PlatformStatus.IDLE):
            self.lbl_state_badge.setStyleSheet("color: #22c55e; font-weight: 700;")
        else:
            self.lbl_state_badge.setStyleSheet("color: #f59e0b; font-weight: 700;")

        self.lbl_err_badge.setText(f"故障：{info.error_text}")
        self.lbl_err_badge.setStyleSheet(
            "color: #ef4444; font-weight: 700;" if info.error != 0 else "color: #94a3b8;"
        )
        self.canvas.update_position(info.x, info.y)

    # -----------------------------------------------------------------------
    # 基础控制与插补指令
    # -----------------------------------------------------------------------
    def cmd_home(self) -> None:
        self.canvas.set_target(0.0, 0.0)
        self._send_frame(CommandBuilder.home(), "回零 (CMD_HOME 0x01)")

    def cmd_stop(self) -> None:
        self._send_frame(CommandBuilder.stop(), "紧急停止 (CMD_STOP 0x06)")

    def cmd_clear_error(self) -> None:
        self._send_frame(CommandBuilder.clear_error(), "清除故障 (CMD_CLEAR_ERROR 0x0B)")

    def cmd_query_status(self, silent: bool = False) -> None:
        self._send_frame(CommandBuilder.query_status(), "查询状态 (CMD_QUERY_STATUS 0x07)", silent=silent)

    def cmd_move_abs(self) -> None:
        x = float(self.spn_abs_x.value())
        y = float(self.spn_abs_y.value())
        spd = int(self.spn_abs_spd.value())
        self.canvas.set_target(x, y)
        self._send_frame(CommandBuilder.move_abs(x, y, spd), f"绝对运动 → ({x:.2f}, {y:.2f}) mm @ {spd} mm/s")

    def cmd_move_rel(self) -> None:
        dx = float(self.spn_rel_dx.value())
        dy = float(self.spn_rel_dy.value())
        spd = int(self.spn_rel_spd.value())
        self.canvas.set_target(self._curr_x + dx, self._curr_y + dy)
        self._send_frame(CommandBuilder.move_rel(dx, dy, spd), f"相对运动 Δ({dx:+.2f}, {dy:+.2f}) mm @ {spd} mm/s")

    def _on_line_use_current_start(self) -> None:
        self.spn_line_x1.setValue(self._curr_x)
        self.spn_line_y1.setValue(self._curr_y)

    def _on_preview_line(self) -> None:
        self.canvas.set_preview_line(
            self.spn_line_x1.value(),
            self.spn_line_y1.value(),
            self.spn_line_x2.value(),
            self.spn_line_y2.value(),
        )

    def cmd_line_interp(self) -> None:
        x1 = float(self.spn_line_x1.value())
        y1 = float(self.spn_line_y1.value())
        x2 = float(self.spn_line_x2.value())
        y2 = float(self.spn_line_y2.value())
        spd = int(self.spn_line_spd.value())
        self.canvas.set_preview_line(x1, y1, x2, y2)
        self._send_frame(
            CommandBuilder.line_interp(x1, y1, x2, y2, spd),
            f"直线插补 ({x1:.1f}, {y1:.1f}) → ({x2:.1f}, {y2:.1f}) mm @ {spd} mm/s",
        )

    def _on_preview_arc(self) -> None:
        self.canvas.set_preview_arc(
            self.spn_arc_xc.value(),
            self.spn_arc_yc.value(),
            self.spn_arc_r.value(),
            self.spn_arc_a0.value(),
            self.spn_arc_a1.value(),
            bool(self.cmb_arc_dir.currentData()),
        )

    def cmd_arc_interp(self) -> None:
        xc = float(self.spn_arc_xc.value())
        yc = float(self.spn_arc_yc.value())
        r = float(self.spn_arc_r.value())
        a0 = float(self.spn_arc_a0.value())
        a1 = float(self.spn_arc_a1.value())
        cw = bool(self.cmb_arc_dir.currentData())
        spd = int(self.spn_arc_spd.value())
        self.canvas.set_preview_arc(xc, yc, r, a0, a1, cw)
        dir_txt = "顺时针" if cw else "逆时针"
        self._send_frame(
            CommandBuilder.arc_interp(xc, yc, r, a0, a1, cw, spd),
            f"圆弧插补 圆心({xc:.1f},{yc:.1f}) R={r:.1f}mm [{a0:.1f}°→{a1:.1f}°] {dir_txt} @ {spd} mm/s",
        )

    def append_log(self, msg: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.txt_log.appendPlainText(f"[{ts}] {msg}")

    def capture_png(self, path: Path) -> bool:
        path.parent.mkdir(parents=True, exist_ok=True)
        return self.grab().save(str(path), "PNG")

    def closeEvent(self, event) -> None:  # noqa: N802
        self._disconnect_serial()
        event.accept()
