"""Shared J18 session displayed across the top bar, command editor and feedback column."""

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox, QDialog, QDoubleSpinBox, QGridLayout, QHBoxLayout, QLabel,
    QPlainTextEdit, QScrollArea, QSizePolicy, QTabWidget, QVBoxLayout,
)

from basic_xy_host.control_bar import ControlBar
from basic_xy_host.direct_controls import DirectControls
from basic_xy_host.protocol import CommandType as Cmd
from basic_xy_host.stage_monitor import StageMonitor
from basic_xy_host.xy_canvas import XYCanvasWidget
from ..ink.ui import BLUE, band, button, glyph, label, rule


def heading(title, symbol):
    row = QHBoxLayout()
    row.setSpacing(7)
    row.addWidget(glyph(symbol, BLUE))
    row.addWidget(label(title, "section"))
    row.addStretch()
    return row


def _pair(row, *fields):
    grid = QGridLayout()
    grid.setHorizontalSpacing(10)
    grid.setVerticalSpacing(4)
    for i, (title, widget) in enumerate(fields):
        grid.addWidget(label(title, "caption"), 0, i)
        widget.setAccessibleName(title)
        widget.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        grid.addWidget(widget, 1, i)
        grid.setColumnStretch(i, 1)
    row.addLayout(grid)


def _movement_form(stage, index):
    page, layout = band("root", True, (8, 12, 8, 10), 11)
    coord = stage._make_coord_spin
    speed = stage._make_speed_spin
    if index == 0:
        stage.spn_abs_x, stage.spn_abs_y = coord(0, 200, 50), coord(0, 200, 50)
        stage.spn_abs_spd = speed()
        _pair(layout, ("目标 X", stage.spn_abs_x), ("目标 Y", stage.spn_abs_y))
        _pair(layout, ("定位速度", stage.spn_abs_spd))
        command, action, title = Cmd.MOVE_ABS, stage.cmd_move_abs, "绝对定位"
    elif index == 1:
        stage.spn_rel_dx, stage.spn_rel_dy = coord(-200, 200, 10), coord(-200, 200, 0)
        stage.spn_rel_spd = speed()
        _pair(layout, ("增量 ΔX", stage.spn_rel_dx), ("增量 ΔY", stage.spn_rel_dy))
        _pair(layout, ("移动速度", stage.spn_rel_spd))
        layout.addWidget(label("以本项开始执行时的平台位置为基准。", "minor"))
        command, action, title = Cmd.MOVE_REL, stage.cmd_move_rel, "相对移动"
    elif index == 2:
        stage.spn_line_x1, stage.spn_line_y1 = coord(0, 200, 20), coord(0, 200, 20)
        stage.spn_line_x2, stage.spn_line_y2 = coord(0, 200, 140), coord(0, 200, 120)
        stage.spn_line_spd = speed()
        _pair(layout, ("起点 X", stage.spn_line_x1), ("起点 Y", stage.spn_line_y1))
        _pair(layout, ("终点 X", stage.spn_line_x2), ("终点 Y", stage.spn_line_y2))
        _pair(layout, ("插补速度", stage.spn_line_spd))
        row = QHBoxLayout()
        stage.btn_use_curr = button("取当前位置为起点", "crosshair", stage._on_line_use_current_start)
        stage.line_preview = button("预览", "scan", stage._on_preview_line)
        row.addWidget(stage.btn_use_curr, 1)
        row.addWidget(stage.line_preview)
        layout.addLayout(row)
        command, action, title = Cmd.SUBMIT_TASK, stage.cmd_line_interp, "直线插补"
    else:
        stage.spn_arc_xc, stage.spn_arc_yc = coord(0, 200, 100), coord(0, 200, 100)
        stage.spn_arc_r = coord(1, 100, 35)
        stage.spn_arc_a0, stage.spn_arc_a1 = QDoubleSpinBox(), QDoubleSpinBox()
        for spin in (stage.spn_arc_a0, stage.spn_arc_a1):
            spin.setRange(-360, 360)
            spin.setDecimals(1)
            spin.setSuffix(" °")
        stage.spn_arc_a1.setValue(180)
        stage.cmb_arc_dir = stage._make_compact_combo(120)
        stage.cmb_arc_dir.addItem("逆时针", False)
        stage.cmb_arc_dir.addItem("顺时针", True)
        stage.spn_arc_spd = speed()
        _pair(layout, ("圆心 X", stage.spn_arc_xc), ("圆心 Y", stage.spn_arc_yc))
        _pair(layout, ("半径 R", stage.spn_arc_r), ("方向", stage.cmb_arc_dir))
        _pair(layout, ("起始角", stage.spn_arc_a0), ("终止角", stage.spn_arc_a1))
        _pair(layout, ("插补速度", stage.spn_arc_spd))
        stage.arc_preview = button("预览圆弧", "scan", stage._on_preview_arc)
        layout.addWidget(stage.arc_preview)
        command, action, title = Cmd.SUBMIT_TASK, stage.cmd_arc_interp, "圆弧插补"
    send = button("加入队列", "layers", action, "primary", color="white")
    if command == Cmd.SUBMIT_TASK:
        send.setToolTip("起点定位和插补作为一个任务入队。两轴已在起点停稳时跳过定位。")
    send.setMinimumHeight(36)
    send.setAccessibleName(title + "加入队列")
    stage._motion_buttons[send] = command
    stage.queue_buttons.append(send)
    layout.addStretch()
    return page


def _connection_and_log(stage):
    stage.cmb_port = stage._make_compact_combo(320)
    stage.cmb_port.setAccessibleName("下位机 J18 串口")
    stage.btn_refresh = button("", "refresh-cw", stage._refresh_ports, "tool", "刷新平台端口")
    stage.btn_connect = button("连接下位机", "usb", stage._on_toggle_connect, "PrimaryBtn", color="white")
    stage.chk_auto_poll = QCheckBox("自动轮询平台状态（50 ms）")
    stage.chk_auto_poll.setChecked(True)
    stage.chk_auto_poll.toggled.connect(stage._on_auto_poll_toggled)
    stage.log_window = QDialog(stage)
    stage.log_window.setWindowTitle("平台通信与运行日志")
    stage.log_window.resize(730, 470)
    log = QVBoxLayout(stage.log_window)
    stage.txt_log = QPlainTextEdit()
    stage.txt_log.setReadOnly(True)
    stage.txt_log.setMaximumBlockCount(400)
    log.addWidget(stage.txt_log, 1)
    stage.chk_show_hex = QCheckBox("显示原始 HEX 协议帧")
    row = QHBoxLayout()
    for widget in (stage.chk_auto_poll, stage.chk_show_hex, button("清空日志", "x", stage.txt_log.clear)):
        row.addWidget(widget)
    log.addLayout(row)
    stage.lbl_sb_left, stage.lbl_sb_right = QLabel(), QLabel()
    log.addWidget(stage.lbl_sb_left)
    log.addWidget(stage.lbl_sb_right)


def build_editor(stage):
    """Build the center column. Connection and telemetry widgets are docked by the host."""
    stage.setWindowFlags(Qt.Widget)
    _connection_and_log(stage)
    stage.monitor = StageMonitor(compact=True)
    stage.lbl_x_val, stage.lbl_y_val = stage.monitor.x, stage.monitor.y
    stage.lbl_conn_badge = stage.monitor.connection
    stage.lbl_state_badge = stage.monitor.state
    stage.lbl_err_badge = stage.monitor.error
    stage.canvas = XYCanvasWidget()
    stage.canvas.compact = True
    stage.canvas.setMinimumSize(185, 133)
    stage.lbl_mouse_coord = label("200 × 200 mm", "minor")
    stage.canvas.mouse_coord_moved.connect(
        lambda x, y: stage.lbl_mouse_coord.setText(f"({x:.1f}, {y:.1f}) mm")
    )
    frame, layout = band("column", True, (13, 13, 13, 12), 10)
    stage.setCentralWidget(frame)
    top = heading("直接控制", "settings-2")
    top.addWidget(button("通信日志", "terminal", stage.log_window.show, "flat"))
    layout.addLayout(top)
    stage.motion_tabs = tabs = QTabWidget()
    stage.queue_buttons = []
    for index, title in enumerate(("绝对", "相对", "直线", "圆弧", "平台设置")):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        if index == 4:
            stage.advanced = DirectControls(stage._send_frame)
            scroll.setWidget(stage.advanced)
        else:
            scroll.setWidget(_movement_form(stage, index))
        tabs.addTab(scroll, title)
    layout.addWidget(tabs, 1)
    for send in stage.queue_buttons:
        layout.addWidget(send)

    def select_editor(index):
        for number, send in enumerate(stage.queue_buttons):
            send.setVisible(number == index)

    tabs.currentChanged.connect(select_editor)
    tabs.setCurrentIndex(2)
    stage.feedback = label("按入队顺序执行，任务之间自动衔接。", "caption")
    stage.feedback.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    layout.addWidget(stage.feedback)
    layout.addWidget(rule())
    actions = heading("平台操作", "crosshair")
    actions.addWidget(button("查询状态", "refresh-cw", stage.cmd_query_status, "flat"))
    layout.addLayout(actions)
    row = QHBoxLayout()
    stage.btn_home = button("机械回零 (H)", "rotate-ccw", stage.cmd_home)
    stage.btn_clear = button("清除故障", "circle-check", stage.cmd_clear_error)
    stage._motion_buttons[stage.btn_home] = Cmd.HOME
    stage._motion_buttons[stage.btn_clear] = Cmd.CLEAR_ERROR
    row.addWidget(stage.btn_home, 1)
    row.addWidget(stage.btn_clear, 1)
    layout.addLayout(row)
    stage.control_bar = ControlBar(stage)
    layout.addWidget(stage.control_bar)


def build_feedback(stage, queue):
    frame, layout = band("column", True, (12, 12, 12, 10), 5)
    queue.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    layout.addWidget(queue)
    layout.addWidget(rule())
    row = heading("平台位置", "move")
    row.addWidget(stage.lbl_mouse_coord)
    stage.clear_trail = button("", "rotate-ccw", stage.canvas.clear_trajectory, "tool", "清除反馈轨迹与预览")
    row.addWidget(stage.clear_trail)
    layout.addLayout(row)
    layout.addWidget(stage.canvas, 1)
    legend = QHBoxLayout()
    for name, color in (
        ("━ 脉冲轨迹", "#007ba3"), ("┄ 定位", "#b65c14"),
        ("┄ 插补", "#157445"), ("● 当前位置", "#9c5315"),
    ):
        key = label(name, "minor")
        key.setStyleSheet(f"color:{color}")
        legend.addWidget(key, 1, Qt.AlignCenter)
    layout.addLayout(legend)
    layout.addWidget(stage.monitor)
    return frame
