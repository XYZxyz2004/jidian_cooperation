"""J18 平台设置。仅生成命令，调度、串口及反馈由平台页统一管理。"""
from __future__ import annotations

from collections.abc import Callable

from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGridLayout, QHBoxLayout,
    QLabel, QMessageBox, QPushButton, QStackedWidget, QVBoxLayout, QWidget,
)

from .protocol import CommandBuilder


def _number(low: float, high: float, value: float, step: float = 1) -> QDoubleSpinBox:
    spin = QDoubleSpinBox()
    spin.setRange(low, high)
    spin.setValue(value)
    spin.setSingleStep(step)
    spin.setAccelerated(True)
    return spin


def _note(text: str) -> QLabel:
    label = QLabel(text)
    label.setWordWrap(True)
    label.setStyleSheet("color:#526882")
    return label


class DirectControls(QWidget):
    """修改外框或运动参数时须再次确认具体写入值。"""

    def __init__(self, send: Callable[[bytes, str], bool], parent=None):
        super().__init__(parent)
        self._send = send
        self._allow_config = False
        self._config_revision = 0

        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        self.selector = QComboBox()
        self.selector.addItems(["软限位与禁区 (09)", "运动参数 (0A)"])
        layout.addWidget(self.selector)
        pages = QStackedWidget()
        pages.addWidget(self._limits_page())
        pages.addWidget(self._motion_page())
        self.selector.currentIndexChanged.connect(pages.setCurrentIndex)
        layout.addWidget(pages)
        self.set_permissions(False)

    def _limits_page(self) -> QWidget:
        page = QWidget()
        grid = QGridLayout(page)
        grid.setContentsMargins(0, 0, 0, 0)
        self.outer = QCheckBox("启用外框")
        self.outer.setChecked(True)
        self.keepout = QCheckBox("启用禁区")
        grid.addWidget(QLabel("单位 mm"), 0, 0)
        grid.addWidget(self.outer, 0, 1)
        grid.addWidget(self.keepout, 0, 2)
        self.bounds = [_number(0, 200, v) for v in (0, 200, 0, 200)]
        self.zone = [_number(0, 200, v) for v in (80, 120, 80, 120)]
        for row, (name, edge, zone) in enumerate(zip(
            ("X 下限", "X 上限", "Y 下限", "Y 上限"), self.bounds, self.zone
        ), 1):
            grid.addWidget(QLabel(name), row, 0)
            grid.addWidget(edge, row, 1)
            grid.addWidget(zone, row, 2)
            self.outer.toggled.connect(edge.setEnabled)
            self.keepout.toggled.connect(zone.setEnabled)
            zone.setEnabled(False)
        grid.addWidget(_note("输入范围 0～200 mm。表单为待写入值，未读取板端配置。"), 5, 0, 1, 3)
        self.outer_only = QPushButton("只写外框")
        self.outer_only.setToolTip("启用指定外框，保留板端禁区")
        self.apply_limits = QPushButton("写入外框与禁区")
        self.outer.toggled.connect(self._update_buttons)
        self.outer_only.clicked.connect(lambda: self._write_limits(True))
        self.apply_limits.clicked.connect(lambda: self._write_limits(False))
        buttons = QHBoxLayout()
        buttons.addWidget(self.outer_only)
        buttons.addWidget(self.apply_limits)
        grid.addLayout(buttons, 6, 0, 1, 3)
        grid.setRowStretch(7, 1)
        return page

    def _motion_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        form = QFormLayout()
        self.max_vel = _number(1, 100, 60)
        self.acc = _number(10, 5000, 500, 10)
        self.step = _number(0.02, 2, 0.1, 0.01)
        form.addRow("最大速度 (mm/s)  1～100", self.max_vel)
        form.addRow("加速度 (mm/s²)  10～5000", self.acc)
        form.addRow("步长 (mm)  0.02～2", self.step)
        self.x_dir, self.y_dir = QComboBox(), QComboBox()
        for axis, box in (("X", self.x_dir), ("Y", self.y_dir)):
            box.addItem("反向 (−1)", -1)
            box.addItem("正向 (+1)", 1)
            form.addRow(f"{axis} 轴方向", box)
        layout.addLayout(form)
        layout.addWidget(_note("表单为待写入值。请核对实际接线和回零方向，改变方向后须重新回零。"))
        self.apply_motion = QPushButton("写入运动参数")
        self.apply_motion.clicked.connect(self._write_motion)
        layout.addWidget(self.apply_motion)
        layout.addStretch()
        return page

    def set_permissions(self, config: bool) -> None:
        if self._allow_config and not config:
            self._config_revision += 1
        self._allow_config = config
        self._update_buttons()

    def _update_buttons(self) -> None:
        self.outer_only.setEnabled(self._allow_config and self.outer.isChecked())
        self.apply_limits.setEnabled(self._allow_config)
        self.apply_motion.setEnabled(self._allow_config)

    def _confirm(self, frame: bytes, name: str, details: str) -> None:
        if not self._allow_config:
            return
        revision = self._config_revision
        answer = QMessageBox.question(
            self, f"确认写入{name}", f"{details}\n\n确认平台已停稳并写入以上设置？",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
        )
        # 对话框期间链路可能断开或发生急停，不能沿用之前的授权。
        if answer == QMessageBox.Yes and revision == self._config_revision and self._allow_config:
            self._send(frame, name)

    def _write_limits(self, outer_only: bool) -> None:
        edges = [spin.value() for spin in self.bounds]
        x0, x1, y0, y1 = (spin.value() for spin in self.zone)
        enabled = self.outer.isChecked()
        zone = (x0, y0, x1, y1) if self.keepout.isChecked() else None
        try:
            if outer_only:
                frame = CommandBuilder.set_outer_limit(*edges)
            else:
                frame = CommandBuilder.set_soft_limit(*edges, outer_enabled=enabled, keepout=zone)
        except ValueError as exc:
            QMessageBox.warning(self, "坐标无效", str(exc))
            return
        outer = ("外框 X {:.2f}～{:.2f}，Y {:.2f}～{:.2f} mm".format(*edges)
                 if enabled else "关闭外框，运动将失去外框软限位保护。")
        if outer_only:
            inner = "保留板端现有禁区。"
        elif zone:
            inner = f"禁区 X {x0:g}～{x1:g}，Y {y0:g}～{y1:g} mm"
        else:
            inner = "关闭禁区，现有禁区将失效。"
        self._confirm(frame, "软限位", f"{outer}\n{inner}\n请核对当前位置和完整运动范围。")

    def _write_motion(self) -> None:
        speed, acc, step = self.max_vel.value(), self.acc.value(), self.step.value()
        dx, dy = self.x_dir.currentData(), self.y_dir.currentData()
        frame = CommandBuilder.set_motion_cfg(speed, acc, step, dx, dy)
        self._confirm(
            frame, "运动参数",
            f"最大速度 {speed:g} mm/s，加速度 {acc:g} mm/s²\n"
            f"步长 {step:g} mm，X 方向 {dx:+d}，Y 方向 {dy:+d}\n"
            "请核对机构允许范围，方向错误可能导致回零时反向运动。改变方向后须重新回零。",
        )
