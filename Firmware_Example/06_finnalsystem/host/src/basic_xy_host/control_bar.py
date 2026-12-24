"""平台页共用的运动进度和异常核实入口。"""
from PySide6.QtWidgets import QGridLayout, QGroupBox, QLabel, QPushButton, QSizePolicy

from .control import AXIS_NAMES, HOME_NAMES, MotionState, PLATFORM_NAMES, TASK_NAMES


class ControlBar(QGroupBox):
    def __init__(self, owner):
        super().__init__("运动调度")
        self.owner = owner
        grid = QGridLayout(self)
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(4)
        self.current = QLabel()
        self.current.setStyleSheet("font-weight:700; color:#184aa9;")
        self.reconcile = QPushButton("核实任务")
        self.reconcile.clicked.connect(owner.manual_reconcile)
        self.detail, self.message = QLabel(), QLabel()
        self.detail.setStyleSheet("color:#415473; font-size:13px;")
        self.message.setStyleSheet("color:#a4570a; font-size:13px;")
        for label in (self.detail, self.message):
            label.setWordWrap(True)
            label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        grid.addWidget(self.current, 0, 0)
        grid.addWidget(self.detail, 0, 1)
        grid.addWidget(self.reconcile, 0, 2)
        grid.addWidget(self.message, 1, 0, 1, 3)
        grid.setColumnStretch(1, 1)

    def refresh(self):
        page = self.owner
        state, status = page.motion_state, page.control_status
        self.reconcile.setVisible(page.unresolved is not None)
        self.current.setText(state.value)
        hint = ""
        if status:
            platform = PLATFORM_NAMES[status.platform_mode]
            if status.platform_mode == 3:
                axes = f"X {HOME_NAMES[status.home_x]}   Y {HOME_NAMES[status.home_y]}"
            else:
                axes = f"X {AXIS_NAMES[status.x_mode]}   Y {AXIS_NAMES[status.y_mode]}"
            progress = ""
            if page.active_task and page.active_task.is_move:
                x, y = page.active_task.endpoint
                progress = f"   ·   {page.active_task.label} ({x:.2f}, {y:.2f}) mm"
            elif page.active_task and page.active_task.state == "等待回执":
                progress = f"   ·   {page.active_task.label} 已提交"
            elif status.task_id:
                progress = (f"   ·   任务 #{status.task_id} {TASK_NAMES[status.task_state]}"
                            f"   {status.segment}/{status.segments} 段")
                if page.active_task and status.task_state == 1:
                    platform = page.active_task.segment_label(status)
            self.detail.setText(f"平台{platform}   ·   {axes}{progress}")
            self.detail.setToolTip(f"设备会话 {status.session_id:08X}  ·  状态序号 {status.sequence}"
                                   f"  ·  任务结果 0x{status.task_error:02X}")
        else:
            self.detail.setToolTip("")
            self.detail.setText("等待 J18 任务状态 F3 v2，请确认固件版本和轮询设置。" if page.online
                                else "连接 J18 并回零后，队列自动执行。")
        if page.unresolved:
            hint = f"{page.unresolved.label} 待核实 · {page.unresolved.detail}"
        elif page.active_task and status and (page.active_task.is_move or status.task_state == 2):
            hint = page.active_task.detail
        elif status and state in (MotionState.NOT_READY, MotionState.ERROR):
            hint = page.path_block_reason()
        self.message.setText(hint)
        self.message.setVisible(bool(hint))
