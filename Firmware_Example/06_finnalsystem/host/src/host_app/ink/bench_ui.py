from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QHBoxLayout,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QStackedWidget,
    QSizePolicy,
    QDialog,
    QTabWidget,
    QVBoxLayout,
)

from ..ui.stage_workspace import build_feedback, heading
from .drawing_panel import DrawingPanel
from .shape_review import StrokePreview
from .ui import BLUE, STYLE, band, button, glyph, icon, label, rule
from .xy_plots import AMBER, GREEN, Plot


def pair(title, names=("X", "Y"), colors=(BLUE, GREEN)):
    row = QHBoxLayout()
    row.addWidget(label(title, "section"))
    row.addStretch()
    for text, color in zip(names, colors):
        item = label("━  " + text)
        item.setStyleSheet(f"color:{color};font-weight:600;")
        row.addWidget(item)
        row.addSpacing(6)
    return row


def page(tabs, title):
    frame, split = band("root", gap=0)
    tabs.addTab(frame, title)
    canvas, left = band("root", True, (18, 14, 18, 12), 6)
    split.addWidget(canvas, 1)
    panel, right = band("side", True, (19, 16, 19, 14), 10)
    scroll = QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setWidget(panel)
    side, column = band("root", True, gap=0)
    side.setFixedWidth(329)
    column.addWidget(scroll, 1)
    split.addWidget(side)
    return left, right


def fields(layout, names):
    grid = QGridLayout()
    grid.setVerticalSpacing(4)
    layout.addLayout(grid)
    values = {}
    for i, name in enumerate(names):
        grid.addWidget(label(name, "caption"), i, 0)
        val = label("—", "number")
        val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        grid.addWidget(val, i, 1)
        values[name] = val
    return grid, values


def sampling_fields(layout):
    grid = QGridLayout()
    grid.setVerticalSpacing(1)
    layout.addLayout(grid)
    values = {}
    for i, (name, align) in enumerate(
        (
            ("采样率", Qt.AlignLeft),
            ("有效样本", Qt.AlignHCenter),
            ("积分时长", Qt.AlignRight),
        )
    ):
        grid.setColumnStretch(i, 1)
        grid.addWidget(label(name, "caption"), 0, i, align)
        value = label("—", "number")
        value.setAccessibleName(name)
        grid.addWidget(value, 1, i, align)
        values[name] = value
    return values


def shape_bar(w):
    frame, row = band("recognition", margins=(12, 6, 10, 6), gap=10)
    # Reserve two lines of detail so a result cannot resize the drawing area.
    frame.setFixedHeight(74)
    w.shape_preview = StrokePreview()
    w.shape_preview.setFixedSize(62, 42)
    row.addWidget(w.shape_preview)
    text = QVBoxLayout()
    text.setSpacing(0)
    w.shape_name = label("等待绘制", "shape")
    w.shape_detail = label("", "minor")
    w.shape_detail.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    text.addWidget(w.shape_name)
    text.addWidget(w.shape_detail)
    row.addLayout(text, 1)
    w.shape_mark = button(
        "开始绘制", "pen-tool", w.mark_shape, "primary",
        "以当前位置为画布原点并开始采集（空格）", color="white",
    )
    w.shape_mark.setMinimumWidth(114)
    w.shape_review = button(
        "分段识别", "scan", w.review_shapes,
        tip="从停笔时固定的识别轨迹中截取一段，沿用整笔坐标",
    )
    w.shape_detail.setWordWrap(True)
    return frame


def build(w):
    w.setWindowTitle("XY 工作台  ·  笔迹识别与平台控制")
    w.setWindowIcon(icon("move", BLUE))
    w.setStyleSheet(
        STYLE
        + """
      QDoubleSpinBox {background:#f8fafc;border:1px solid #ced9e6;border-radius:4px;
                      font:14px "Consolas";padding:4px 6px;min-height:20px;}
      QDoubleSpinBox:focus {border-color:#2359dc;}
      QLabel#level {font-weight:600;color:#007962;}
      QFrame#recognition {background:#f1f6fe;border:1px solid #dbe6f8;border-radius:7px;}
      QLabel#shape {font-size:21px;font-weight:700;color:#184aa9;}
      QLabel#shapeStatus {font-size:14px;font-weight:700;color:#184aa9;padding-right:9px;}
      QFrame#side {background:#f9fbfd;}
      QFrame#column {background:white; border:1px solid #d9e2ee; border-radius:8px;}
      QFrame#header QLabel#portTitle {color:#e7eefb; font-weight:600;}
      QFrame#header QPushButton#PrimaryBtn:enabled {color:white; background:#2359dc; border-color:#2359dc;}
      QFrame#header QPushButton#DangerBtn {color:white; background:#b13a32; border-color:#b13a32;}
      QFrame#column QPushButton {padding:6px 8px;}
      QFrame#column QPushButton#tool {padding:3px;}
      QTabWidget::pane {background:white; border:1px solid #dbe2ec; border-radius:4px;}
      QTabBar::tab {background:#f1f5fb; color:#415473; padding:8px 14px;}
      QTabBar::tab:selected {background:#e6efff; color:#184aa9; border-bottom:2px solid #2359dc;}
      QLabel#pos {font:bold 20px "Consolas";}
      QLabel#device {color:#52637b; font:12px "Microsoft YaHei UI";}
      QPushButton#relative, QPushButton#short, QPushButton#pen {padding:5px 3px;background:#fff;color:#52637b;}
      QPushButton#pen {border-top-right-radius:0;border-bottom-right-radius:0;}
      QPushButton#relative {border-radius:0;}
      QPushButton#short {border-top-left-radius:0;border-bottom-left-radius:0;}
      QPushButton#relative:checked, QPushButton#short:checked, QPushButton#pen:checked {
          background:#e4edff;border-color:#7299e9;color:#184aa9;font-weight:600;}
    """
    )
    w.resize(1340, 836)
    w.setMinimumSize(1080, 660)
    root, stack = band("paper", True, gap=0)
    w.setCentralWidget(root)
    stage = w.session
    header, top = band("header", margins=(14, 11, 14, 11), gap=8)
    stack.addWidget(header)
    top.addWidget(glyph("move", "#87b8ff", 22))
    top.addWidget(label("XY 工作台", "brand"))
    top.addSpacing(12)
    w.port = QComboBox()
    w.port.setAccessibleName("IMU 串口")
    w.port.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
    w.port.view().setMinimumWidth(280)
    w.scan = button("", "refresh-cw", w.ports, "tool", "刷新 IMU 串口")
    w.connect = button("连接 IMU", "plug", w.connection, "primary", color="white")
    w.connect.setMinimumWidth(105)
    for title, combo, refresh, connect in (
        ("IMU", w.port, w.scan, w.connect),
        ("平台 J18", stage.cmb_port, stage.btn_refresh, stage.btn_connect),
    ):
        top.addWidget(label(title, "portTitle"))
        combo.setMinimumWidth(95)
        top.addWidget(combo, 1)
        top.addWidget(refresh)
        top.addWidget(connect)
        top.addSpacing(9)
    w.stop_all = button(
        "急停  Esc", "square", w.emergency, "danger",
        "立即请求平台停机，暂停整个运动队列。链路不可用时请现场确认停机。", "white"
    )
    w.stop_all.setMinimumWidth(108)
    top.addWidget(w.stop_all)
    w.link, w.stage_link = label("离线", "device"), label("平台离线", "device")
    w.link.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    w.link.setAlignment(Qt.AlignRight | Qt.AlignVCenter)

    w.imu_tools = QDialog(w)
    w.imu_tools.setWindowTitle("IMU 标定与调试")
    w.imu_tools.resize(970, 655)
    tools = QVBoxLayout(w.imu_tools)
    tools.setContentsMargins(0, 0, 0, 0)
    toolbar, bar = band("toolbar", margins=(12, 8, 12, 8))
    tools.addWidget(toolbar)
    w.tabs = QTabWidget()
    tools.addWidget(w.tabs, 1)
    w.imu_mode = button(
        "模式 —", "refresh-cw", w.read_imu_mode,
        tip="读取 IMU 内部六轴或九轴算法模式。点击重新查询，不改变设备配置。",
    )
    w.imu_mode.setFixedWidth(116)
    w.tilt_assist = QCheckBox("设备倾角辅助")
    w.tilt_assist.setChecked(w.cfg.tilt_assist)
    w.tilt_assist.setToolTip(
        "使用 IMU 的横滚和俯仰角辅助重力补偿。关闭后仅由六轴数据推算。\n"
        "不切换设备模式。建议停稳后切换，绘制和记录期间不可切换。"
    )
    w.tilt_assist.toggled.connect(w.settings_changed)
    w.load = button("回放 CSV", "file-input", w.load_csv)
    w.demo = button("模拟输入", "play", w.start_demo)
    w.record = button("开始记录", "circle-dot", w.toggle_record, color="#c23838")
    w.open = button("", "folder-open", w.open_output, "tool", "打开调试记录")
    for b in (w.imu_mode, w.tilt_assist, w.load, w.demo):
        bar.addWidget(b)
    bar.addStretch(1)
    bar.addWidget(w.record)
    bar.addWidget(w.open)
    w.drawing = DrawingPanel(stage)
    w.drawing.idle.connect(w.transfer_finished)
    workspace, columns = band("paper", margins=(10, 10, 10, 8), gap=9)
    stack.addWidget(workspace, 1)
    w.ink_column, left = band("column", True, (14, 13, 14, 12), 10)
    w.feedback_column = build_feedback(stage, w.drawing)
    columns.addWidget(w.ink_column, 32)
    stage.setMinimumWidth(338)
    columns.addWidget(stage, 30)
    columns.addWidget(w.feedback_column, 38)
    row = heading("轨迹识别", "pen-tool")
    row.addWidget(w.link, 4)
    left.addLayout(row)
    row = QHBoxLayout()
    w.position_title = label("本轮轨迹  /  mm", "caption")
    row.addWidget(w.position_title)
    row.addStretch()
    w.view_round = button("看里程计", "layers", w.toggle_path, "flat",
                          "切换本轮笔迹与实时里程计，不改变本轮采样和运动队列")
    row.addWidget(w.view_round)
    w.motion = label("待连接", "level")
    row.addWidget(w.motion)
    left.addLayout(row)
    w.plots = QStackedWidget()
    w.live_path, w.round_path = Plot(True), Plot(True)
    w.plots.addWidget(w.live_path)
    w.plots.addWidget(w.round_path)
    left.addWidget(w.plots, 1)
    pos = QHBoxLayout()
    w.coords = []
    for name, color in (("X", BLUE), ("Y", GREEN)):
        axis = label(name)
        axis.setStyleSheet(f"color:{color};font-weight:700;")
        pos.addWidget(axis)
        v = label("—", "pos")
        v.setStyleSheet(f"color:{color}")
        v.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        pos.addWidget(v, 1)
        w.coords.append(v)
    left.addLayout(pos)
    row = QHBoxLayout()
    w.original = QCheckBox("修正前")
    w.original.hide()
    w.original.setToolTip("叠加停稳回算前的橙色轨迹")
    w.original.toggled.connect(w.dirty)
    w.scale = QComboBox()
    w.scale.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
    w.scale.setMinimumWidth(100)
    w.scale.setStyleSheet("QComboBox {padding:5px 6px;} QComboBox::drop-down {width:19px;}")
    w.scale.view().setMinimumWidth(138)
    w.scale.addItem("自动范围", 0)
    w.scale.setToolTip("自动范围随轨迹连续扩展。选定毫米范围后，坐标比例保持固定。")
    for mm in (10, 25, 50, 100, 250, 500, 1000):
        w.scale.addItem(f"± {mm} mm", mm)
    row.addWidget(w.scale)
    w.freeze = button(
        "冻结",
        "pause",
        w.freeze_view,
        tip="只暂停调试曲线和实时里程计视图，本轮笔迹、采集与队列继续更新",
    )
    w.freeze.setCheckable(True)
    w.canvas_zero = button(
        "画布归零",
        "crosshair",
        w.zero_canvas,
        tip="回到实时画布，以当前点为显示原点。保留里程计、本轮轨迹和记录。",
    )
    row.addWidget(w.canvas_zero)
    w.zero = button(
        "里程计归零",
        "rotate-ccw",
        w.zero_position,
        tip="停稳后按 Z，重置里程计与本轮轨迹，保留校准和运动队列。",
    )
    row.addWidget(w.zero)
    left.addLayout(row)
    left.addWidget(rule())
    left.addWidget(shape_bar(w))
    actions = QHBoxLayout()
    actions.addWidget(w.shape_mark, 1)
    actions.addWidget(w.shape_review, 1)
    w.shape_mark.setMinimumHeight(37)
    w.shape_review.setMinimumHeight(37)
    left.addLayout(actions)
    w.outline = label("识别成功后自动加入运动队列", "caption")
    w.outline.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    left.addWidget(w.outline)
    left.addWidget(rule())
    aux = QHBoxLayout()
    w.tools_button = button("标定与调试", "settings-2", lambda: w.show_tools(1))
    w.debug_button = button("回放与记录", "activity", lambda: w.show_tools(0))
    aux.addWidget(w.tools_button, 1)
    aux.addWidget(w.debug_button, 1)
    left.addLayout(aux)

    left, right = page(w.tabs, "曲线与记录")
    w.panels = [right]
    row = pair("实时曲线")
    w.trace_labels = (row.itemAt(2).widget(), row.itemAt(4).widget())
    w.channel = QComboBox()
    w.channel.addItems(
        ["速度  mm/s", "加速度  mm/s²", "位移  mm", "补偿残差  mg", "采样间隔  ms"]
    )
    w.channel.setToolTip("采样间隔曲线中，蓝色为串口到达间隔，绿色为实际积分间隔。")
    w.span = QComboBox()
    for seconds in (2, 5, 10, 30, 60):
        w.span.addItem(f"{seconds} 秒", seconds)
    w.span.setCurrentIndex(2)
    row.addWidget(w.channel)
    row.addWidget(w.span)
    left.addLayout(row)
    w.trace = Plot()
    left.addWidget(w.trace, 3)
    modes = QHBoxLayout()
    modes.setSpacing(0)
    w.estimator = QButtonGroup(w)
    for i, key, title, symbol, tip in [
        (
            2,
            "pen",
            "XY 里程计",
            "move",
            "默认实时估计。起步和直行保留速度，持续运动时抑制低频漂移，停稳保留位置。",
        ),
        (
            0,
            "relative",
            "连续对照",
            "activity",
            "连续挥动的相对变化。慢动作会衰减，不能用来测量绝对位置。",
        ),
        (
            1,
            "short",
            "短程回算",
            "ruler",
            "两次停稳间的位移估计。长时间不停会累积误差。",
        ),
    ]:
        b = QPushButton(title)
        b.setObjectName(key)
        b.setIcon(icon(symbol, BLUE))
        b.setCheckable(True)
        b.setToolTip(tip)
        b.setCursor(Qt.PointingHandCursor)
        w.estimator.addButton(b, i)
        modes.addWidget(b, 1)
    w.estimator.button(2).setChecked(True)
    w.estimator.idClicked.connect(w.select_estimator)
    right.addLayout(modes)
    view = QHBoxLayout()
    view.addWidget(w.original)
    view.addStretch()
    view.addWidget(w.freeze)
    right.addLayout(view)
    right.addWidget(rule())
    w.kin_grid, w.kin = fields(
        right, ["速度 X", "速度 Y", "加速度 X", "加速度 Y", "累计路程", "距原点"]
    )
    right.addWidget(rule())
    sampling = QHBoxLayout()
    sampling.addWidget(label("采样与链路", "section"))
    sampling.addStretch()
    w.link_counts = label("", "minor")
    sampling.addWidget(w.link_counts)
    right.addLayout(sampling)
    w.stats = sampling_fields(right)
    w.baseline_info = label("静止基准未建立", "caption")
    w.baseline_info.setWordWrap(True)
    right.addWidget(w.baseline_info)
    right.addWidget(
        button(
            "手持静止校准", "crosshair", lambda: w.show_tools(1),
            tip="重新采样可更新姿态基准和陀螺零偏，并初始化里程计。",
        )
    )
    right.addStretch()
    left, right = page(w.tabs, "静止校准")
    w.panels.append(right)
    row = pair("静止加速度残差  /  mg")
    w.cal_source = label("待测量", "minor")
    row.addWidget(w.cal_source)
    left.addLayout(row)
    w.noise = Plot()
    left.addWidget(w.noise, 3)
    left.addWidget(rule())
    left.addLayout(pair("距原点漂移  /  mm", ("未抑制", "当前参数"), (AMBER, GREEN)))
    w.drift = Plot()
    w.drift.colors = (AMBER, GREEN)
    left.addWidget(w.drift, 3)
    left.addWidget(rule())
    _, w.summary = fields(
        left,
        [
            "平面噪声 σ  ·  X / Y",
            "陀螺零偏  ·  X / Y / Z",
            "漂移峰值  ·  未抑制 / 当前",
        ],
    )
    title = QHBoxLayout()
    title.addWidget(label("手持静止采样", "section"))
    title.addStretch()
    w.duration = QComboBox()
    for n in (1, 2, 3, 5, 10, 15, 30, 60):
        w.duration.addItem(f"{n} 秒", n)
    w.duration.setCurrentIndex(2)
    title.addWidget(w.duration)
    right.addLayout(title)
    w.calibrate = button(
        "开始静止采样", "crosshair", w.request_calibration, "primary", color="white"
    )
    w.calibrate.setFixedHeight(37)
    right.addWidget(w.calibrate)
    w.progress = QProgressBar()
    w.progress.setTextVisible(False)
    w.progress.setFixedHeight(4)
    right.addWidget(w.progress)
    w.cal_state = label("尚无静止记录", "caption")
    w.cal_state.setWordWrap(True)
    right.addWidget(w.cal_state)
    right.addWidget(rule())
    right.addWidget(label("平面补偿", "section"))
    grid = QGridLayout()
    right.addLayout(grid)
    w.edits = {}
    for i, (key, name, suffix, low, high, step) in enumerate(
        [
            ("trim_x", "X 零偏", " mg", -50, 50, 0.1),
            ("trim_y", "Y 零偏", " mg", -50, 50, 0.1),
            ("deadband", "加速度死区", " mg", 0, 50, 0.1),
            ("gyro_limit", "静止角速度", " °/s", 0.1, 30, 0.1),
            ("hold", "静止持续时间", " s", 0.05, 2, 0.05),
            ("cutoff", "低通截止频率", " Hz", 0, 45, 0.5),
        ]
    ):
        box = QDoubleSpinBox()
        box.setRange(low, high)
        box.setDecimals(2 if key == "hold" else 1)
        box.setSingleStep(step)
        box.setSuffix(suffix)
        box.setValue(getattr(w.cfg, key))
        box.setAccessibleName(name)
        box.setKeyboardTracking(False)
        box.setFixedWidth(122)
        if key == "cutoff":
            box.setSpecialValueText("关闭")
        grid.addWidget(label(name, "caption"), i, 0)
        grid.addWidget(box, i, 1)
        w.edits[key] = box
        box.valueChanged.connect(w.settings_changed)
    w.zupt = QCheckBox("停稳锁定与短程轨迹修正")
    w.zupt.setChecked(True)
    w.zupt.toggled.connect(w.settings_changed)
    right.addWidget(w.zupt)
    w.stop_here = button(
        "手动停稳（S）", "crosshair", w.confirm_stop,
        tip="确认手已停稳，清零速度并保留位置。不会停止绘制或发送指令。",
    )
    right.addWidget(w.stop_here)
    right.addStretch()
    w.recommend = button("按噪声调整阈值", "settings-2", w.use_noise)
    w.save = button("保存校准记录", "download", w.save_calibration)
    right.addWidget(w.recommend)
    right.addWidget(w.save)
    bottom, bar = band("footer", margins=(19, 8, 19, 8))
    w.footer = bottom
    stack.addWidget(bottom)
    w.shape_status = label("", "shapeStatus")
    bar.addWidget(w.shape_status)
    w.note = label("", "caption")
    w.note.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
    bar.addWidget(w.note, 1)
    w.rec_state = label("", "level")
    bar.addWidget(w.rec_state)
    bar.addWidget(w.stage_link)
