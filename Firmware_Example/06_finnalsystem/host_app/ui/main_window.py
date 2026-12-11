"""五模式智能 XY 工作台上位机主控窗口。

集成功能：
1. 顶部全局导航栏：五种工作模式一键切换、姿态软零位校准、工作台回零、独立红色急停按钮；
2. 左侧控制面板（带滚动区）：
   - BWT901CL 传感器连接（115200bps 物理串口/蓝牙SPP + 7 种协议级仿真剧本 + 鼠标交互虚拟倾角摇杆）；
   - 下位机接口切换（内置数字孪生虚拟工作台 vs 预留 STM32 下位机协议桩）；
   - 虚拟电子围栏与智能手势快捷识别开关；
   - 五种工作模式独立参数与操作页栈（模式一~模式五全覆盖）；
3. 中部主可视化区：BWT901CL 三维实时姿态仪 + 双滚珠丝杠 XY 数字孪生画布 + 6 路遥测指标卡 + 双通道实时示波器；
4. 右侧监控区：当前模式实时指标摘要 + 【下位机预留接口协议帧实时监视器】 + 系统运行日志。
"""
from __future__ import annotations

import json
import time
from collections import deque
from pathlib import Path
from typing import Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QAction, QFont, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QAbstractButton,
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QSplitter,
    QStackedWidget,
    QStatusBar,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..config import (
    APP_TITLE,
    APP_VERSION,
    FONT_MONO,
    IMU_BAUD_OPTIONS,
    IMU_FIXED_BAUD,
    MODE_NAMES,
    MODE_SHORT_DESC,
    RECORDS_DIR,
    SCREENSHOTS_DIR,
    StageMechanicalConfig,
    ThemeColors as TC,
    UI_REFRESH_INTERVAL_MS,
    WorkMode,
)
from ..core.geometry import DEFAULT_DEMO_GCODE, PRESET_CATALOG, polyline_length
from ..core.gesture import GestureRecognizer, GestureType
from ..core.modes import (
    AutoPresetModeController,
    AxisLockMode,
    PrecisionModeController,
    PrecisionSubMode,
    SmartDrawingModeController,
    SomatosensoryModeController,
    TeachPlaybackModeController,
    TeachState,
)
from ..core.storage import TrajectoryRepository, export_teach_csv, import_teach_csv
from ..hal.imu_driver import (
    BaseImuDriver,
    ImuRingBuffer,
    SerialImuDriver,
    SimImuDriver,
    SimScenario,
    scan_serial_ports,
)
from ..hal.stage_interface import (
    LowerComputerInterface,
    ReservedStm32StageDriver,
    VirtualStageDriver,
)
from ..protocol.bwt901cl import (
    ALG_OPTIONS,
    AttitudeZeroCalibrator,
    BANDWIDTH_OPTIONS,
    CMD_ALG_6AXIS,
    CMD_ALG_9AXIS,
    CMD_CAL_ACCEL,
    CMD_CAL_MAG_SPHERE,
    CMD_CAL_NORMAL,
    CMD_FACTORY_RESET,
    CMD_REBOOT,
    CMD_RRATE_100HZ,
    CMD_RSW_FULL_9AXIS,
    CMD_SAVE,
    CMD_XY_ANGLE_REF,
    CMD_ZERO_YAW_6AXIS,
    GYROCAL_OPTIONS,
    ImuSample,
    ORIENT_OPTIONS,
    REG_AXOFFSET,
    REG_AXIS6,
    REG_BANDWIDTH,
    REG_BATTERY,
    REG_GXOFFSET,
    REG_GYROCAL,
    REG_HXOFFSET,
    REG_HXR,
    REG_ORIENT,
    REG_RRATE,
    REG_RSW,
    REG_VERSION,
    REGISTER_NAME_MAP,
    RRATE_OPTIONS,
    RSW_BIT_OPTIONS,
    build_config_transaction,
    build_read_reg,
    build_unlock_transaction,
    build_write_reg,
)
from .widgets.attitude_3d import Bwt901cl3DWidget
from .widgets.cards import TelemetryCard, VirtualTiltPad
from .widgets.digital_twin_canvas import XYDigitalTwinCanvas
from .widgets.scope_widget import DualRealtimeScope


class MainWindow(QMainWindow):
    """机电传动控制大作业——五模式智能 XY 工作台上位机主窗口。"""

    def __init__(self, auto_start_sim: bool = True) -> None:
        super().__init__()
        self.setWindowTitle(f"{APP_TITLE} v{APP_VERSION}")
        self.resize(1580, 950)

        # 1. 核心状态与硬件抽象实例
        self.mech = StageMechanicalConfig()
        self.calibrator = AttitudeZeroCalibrator()
        self.imu_ring = ImuRingBuffer(capacity=2400)
        self._imu_queue: deque[ImuSample] = deque(maxlen=4000)
        self.imu_driver: Optional[BaseImuDriver] = None
        self.last_sample: Optional[ImuSample] = None

        # 下位机驱动（支持运行时热切换：数字孪生虚拟台 <-> STM32 协议桩 <-> STM32 USB-CDC 实机）
        self.virtual_stage = VirtualStageDriver(self.mech)
        self.reserved_stm32_stage = ReservedStm32StageDriver(self.mech, enable_physical_serial=False)
        self.real_stm32_stage = ReservedStm32StageDriver(self.mech, enable_physical_serial=True)
        self.stage: LowerComputerInterface = self.virtual_stage
        self.stage.connect()

        # 2. 五种工作模式控制器 + 跨模式手势识别 + SQLite 轨迹库
        self.repo = TrajectoryRepository()
        self.gesture = GestureRecognizer()
        self.current_mode: WorkMode = WorkMode.SOMATOSENSORY

        self.ctrl_soma = SomatosensoryModeController(self.stage, self.mech)
        self.ctrl_prec = PrecisionModeController(self.stage, self.mech)
        self._teach_soma_helper = SomatosensoryModeController(self.stage, self.mech)
        self.ctrl_teach = TeachPlaybackModeController(self.stage, self._teach_soma_helper, on_log=self.append_log)
        self.ctrl_draw = SmartDrawingModeController(self.stage, self.mech, on_log=self.append_log)
        self.ctrl_auto = AutoPresetModeController(self.stage, self.mech, on_log=self.append_log)

        self._last_logged_cmd_count = 0
        self._last_tick_t = time.perf_counter()

        # 3. 构建界面与菜单
        self._build_ui()
        self._build_menus()
        self._bind_shortcuts()
        self._refresh_serial_ports()
        self._refresh_teach_db_list()
        self.switch_work_mode(WorkMode.SOMATOSENSORY)

        # 4. 主控 30Hz 定时器
        self._timer = QTimer(self)
        self._timer.setInterval(UI_REFRESH_INTERVAL_MS)
        self._timer.timeout.connect(self._on_main_tick)
        self._timer.start()

        self.append_log("系统初始化就绪：下位机接口当前挂载【数字孪生虚拟工作台】（可在左侧切换为 STM32 预留接口桩）。")
        if auto_start_sim:
            self.start_sim_imu(SimScenario.CRUISE_MULTISPEED)

    # =======================================================================
    # 顶层布局构建
    # =======================================================================
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(6)

        root.addWidget(self._build_top_bar(), 0)

        body = QHBoxLayout()
        body.setSpacing(8)
        body.addWidget(self._build_left_dock(), 0)
        body.addWidget(self._build_center_workspace(), 1)
        body.addWidget(self._build_right_monitor(), 0)
        root.addLayout(body, 1)

        sb = QStatusBar()
        self.setStatusBar(sb)
        self.lbl_sb_mode = QLabel("当前模式：--")
        self.lbl_sb_diag = QLabel("IMU: 未连接 | 下位机: 数字孪生虚拟台")
        sb.addWidget(self.lbl_sb_mode, 1)
        sb.addPermanentWidget(self.lbl_sb_diag)

    def _build_top_bar(self) -> QWidget:
        bar = QGroupBox()
        bar.setStyleSheet(
            f"QGroupBox {{ background-color: {TC.PANEL}; border: 1px solid {TC.BORDER}; "
            f"border-radius: 7px; margin-top: 0px; padding: 6px 10px; }}"
        )
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(4, 2, 4, 2)
        lay.setSpacing(6)

        title = QLabel("智能 XY 工作台五模式控制台")
        title.setStyleSheet("font-size: 14px; font-weight: 700; color: #f8fafc; margin-right: 8px;")
        lay.addWidget(title)

        self.mode_btn_group = QButtonGroup(self)
        self.mode_btn_group.setExclusive(True)
        self.mode_buttons: dict[WorkMode, QPushButton] = {}
        for m in WorkMode:
            btn = QPushButton(MODE_NAMES[m])
            btn.setObjectName("ModeTabBtn")
            btn.setCheckable(True)
            btn.clicked.connect(lambda checked=False, mode=m: self.switch_work_mode(mode))
            self.mode_btn_group.addButton(btn, int(m))
            self.mode_buttons[m] = btn
            lay.addWidget(btn)

        lay.addStretch(1)

        self.btn_zero_att = QPushButton("姿态软归零 (Z)")
        self.btn_zero_att.setToolTip("四元数共轭软件相对归零（9轴与6轴模式通用，不损耗传感器Flash）")
        self.btn_zero_att.clicked.connect(self.calibrate_software_zero)
        lay.addWidget(self.btn_zero_att)

        self.btn_stage_home = QPushButton("工作台回零 (H)")
        self.btn_stage_home.clicked.connect(self._on_stage_home)
        lay.addWidget(self.btn_stage_home)

        self.btn_estop = QPushButton("紧急停止 (ESC)")
        self.btn_estop.setObjectName("DangerBtn")
        self.btn_estop.setMinimumWidth(118)
        self.btn_estop.clicked.connect(self.trigger_emergency_stop)
        lay.addWidget(self.btn_estop)
        return bar

    # =======================================================================
    # 左侧：双页签分区（工作模式控制 | 硬件连接与全量配置），彻底消除控件遮挡与折叠
    # =======================================================================
    def _build_left_dock(self) -> QWidget:
        dock = QWidget()
        dock.setFixedWidth(404)
        dock_lay = QVBoxLayout(dock)
        dock_lay.setContentsMargins(0, 0, 0, 0)
        dock_lay.setSpacing(6)

        # 顶部常驻硬件状态速览条（任何模式下都一眼看清传感器与下位机状态）
        status_strip = QGroupBox()
        status_strip.setStyleSheet(
            f"QGroupBox {{ background-color: {TC.PANEL}; border: 1px solid {TC.BORDER}; "
            f"border-radius: 6px; margin-top: 0px; padding: 4px 8px; }}"
        )
        ss_lay = QHBoxLayout(status_strip)
        ss_lay.setContentsMargins(2, 1, 2, 1)
        ss_lay.setSpacing(6)
        self.lbl_quick_hw = QLabel("IMU: 待连接 | 下位机: 虚拟工作台")
        self.lbl_quick_hw.setStyleSheet(f"color: {TC.CYAN}; font-size: 11px; font-weight: 600;")
        btn_quick_hw = QPushButton("去配置")
        btn_quick_hw.setFixedHeight(22)
        btn_quick_hw.setFixedWidth(56)
        btn_quick_hw.clicked.connect(lambda: self.left_tabs.setCurrentIndex(1))
        ss_lay.addWidget(self.lbl_quick_hw, 1)
        ss_lay.addWidget(btn_quick_hw)
        dock_lay.addWidget(status_strip, 0)

        self.left_tabs = QTabWidget()

        # ---- 左侧页签 1：五模式控制 + 紧凑安全围栏/手势开关（确保 5 种模式全部完整一屏可见）----
        mode_scroll = QScrollArea()
        mode_scroll.setWidgetResizable(True)
        mode_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        mode_container = QWidget()
        mlay = QVBoxLayout(mode_container)
        mlay.setContentsMargins(4, 6, 6, 6)
        mlay.setSpacing(8)

        self.mode_stack = QStackedWidget()
        self.mode_stack.addWidget(self._build_page_mode1_soma())
        self.mode_stack.addWidget(self._build_page_mode2_precision())
        self.mode_stack.addWidget(self._build_page_mode3_teach())
        self.mode_stack.addWidget(self._build_page_mode4_drawing())
        self.mode_stack.addWidget(self._build_page_mode5_auto())
        mlay.addWidget(self.mode_stack)
        mlay.addWidget(self._build_safety_gesture_group())
        mlay.addStretch(1)
        mode_scroll.setWidget(mode_container)
        self.left_tabs.addTab(mode_scroll, "工作模式控制")

        # ---- 左侧页签 2：硬件配置（姿态传感器集中区[连接/写寄存器/读寄存器] + STM32协议配置区）----
        self.hw_scroll = QScrollArea()
        self.hw_scroll.setWidgetResizable(True)
        self.hw_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        hw_container = QWidget()
        hlay = QVBoxLayout(hw_container)
        hlay.setContentsMargins(4, 6, 4, 6)
        hlay.setSpacing(6)
        hlay.addWidget(self._build_imu_unified_group())
        hlay.addWidget(self._build_stage_hw_config_group())
        hlay.addStretch(1)
        self.hw_scroll.setWidget(hw_container)
        self.left_tabs.addTab(self.hw_scroll, "硬件配置")

        dock_lay.addWidget(self.left_tabs, 1)
        return dock

    @staticmethod
    def _configure_compact_combo(cmb: QComboBox, popup_min_width: int = 210) -> QComboBox:
        """避免长下拉项撑宽 QScrollArea 导致右侧按钮被裁切，同时保证下拉弹层可读。"""
        cmb.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        cmb.setMinimumContentsLength(6)
        cmb.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        cmb.setMinimumWidth(72)
        if cmb.view() is not None:
            cmb.view().setMinimumWidth(popup_min_width)
        return cmb

    def _on_imu_cfg_tab_changed(self, idx: int) -> None:
        """动态收紧姿态传感器集中配置区子页签高度，消除非激活页带来的多余空白。"""
        for i in range(self.imu_cfg_tabs.count()):
            w = self.imu_cfg_tabs.widget(i)
            if w is None:
                continue
            if i == idx:
                w.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Preferred)
            else:
                w.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.imu_cfg_tabs.updateGeometry()
        self.imu_cfg_tabs.adjustSize()

    def _build_imu_unified_group(self) -> QGroupBox:
        """所有姿态传感器设置统一集中在此处，严格按『连接链路(非寄存器) / 写寄存器 / 读寄存器』分类。"""
        g = QGroupBox("姿态传感器集中配置 (BWT901CL / WT901BLECL)")
        lay = QVBoxLayout(g)
        lay.setContentsMargins(8, 12, 8, 8)
        lay.setSpacing(5)

        self.imu_cfg_tabs = QTabWidget()
        self.imu_cfg_tabs.addTab(self._build_imu_subtab_link(), "连接与链路")
        self.imu_cfg_tabs.addTab(self._build_imu_subtab_write_reg(), "写寄存器")
        self.imu_cfg_tabs.addTab(self._build_imu_subtab_read_reg(), "读寄存器")
        self.imu_cfg_tabs.currentChanged.connect(self._on_imu_cfg_tab_changed)
        self._on_imu_cfg_tab_changed(0)

        lay.addWidget(self.imu_cfg_tabs)
        return g

    def _build_imu_subtab_link(self) -> QWidget:
        """子页 1：上位机链路层与软件零偏（非传感器寄存器）。"""
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.setSpacing(6)

        form = QFormLayout()
        form.setSpacing(5)
        port_row = QHBoxLayout()
        port_row.setSpacing(4)
        self.cmb_imu_port = self._configure_compact_combo(QComboBox(), popup_min_width=240)
        btn_refresh = QPushButton("刷新")
        btn_refresh.setFixedWidth(48)
        btn_refresh.clicked.connect(self._refresh_serial_ports)
        port_row.addWidget(self.cmb_imu_port, 1)
        port_row.addWidget(btn_refresh)
        form.addRow("实机端口:", port_row)

        self.cmb_imu_baud = self._configure_compact_combo(QComboBox(), popup_min_width=160)
        for b in IMU_BAUD_OPTIONS:
            self.cmb_imu_baud.addItem(f"{b} bps" + (" (默认)" if b == IMU_FIXED_BAUD else ""), b)
        form.addRow("波特率:", self.cmb_imu_baud)
        lay.addLayout(form)

        hw_btns = QHBoxLayout()
        hw_btns.setSpacing(5)
        self.btn_hw_imu_conn = QPushButton("连接实机传感器")
        self.btn_hw_imu_conn.setObjectName("PrimaryBtn")
        self.btn_hw_imu_conn.clicked.connect(self._on_connect_real_imu)
        btn_hw_imu_disc = QPushButton("断开")
        btn_hw_imu_disc.setFixedWidth(56)
        btn_hw_imu_disc.clicked.connect(self.stop_imu_driver)
        hw_btns.addWidget(self.btn_hw_imu_conn, 1)
        hw_btns.addWidget(btn_hw_imu_disc)
        lay.addLayout(hw_btns)

        # 上位机软件相对零点（不写寄存器，不损耗 Flash）
        sw_zero_row = QHBoxLayout()
        sw_zero_row.setSpacing(5)
        btn_sw_zero = QPushButton("软件姿态归零 (Z)")
        btn_sw_zero.setToolTip("上位机四元数共轭相对零偏，6轴/9轴通用，不写传感器寄存器")
        btn_sw_zero.clicked.connect(self.calibrate_software_zero)
        btn_sw_clr = QPushButton("清除软件零偏")
        btn_sw_clr.clicked.connect(self.clear_software_zero)
        sw_zero_row.addWidget(btn_sw_zero, 1)
        sw_zero_row.addWidget(btn_sw_clr, 1)
        lay.addLayout(sw_zero_row)

        note_hw = QLabel("链路层(非寄存器)：115200 bps 自动识别 11B(BT2.0) 与 20B(BLE5.0 0x55 0x61)。")
        note_hw.setObjectName("MutedHint")
        note_hw.setWordWrap(True)
        lay.addWidget(note_hw)

        # 离线协议级仿真源与虚拟倾角摇杆
        sim_hdr = QLabel("离线协议仿真源 / 虚拟摇杆:")
        sim_hdr.setStyleSheet(f"color: {TC.CYAN}; font-size: 11px; font-weight: 600; margin-top: 2px;")
        lay.addWidget(sim_hdr)

        self.cmb_sim_scenario = self._configure_compact_combo(QComboBox(), popup_min_width=240)
        for sc in SimScenario:
            self.cmb_sim_scenario.addItem(sc.value, sc)
        self.cmb_sim_scenario.setCurrentIndex(1)
        self.cmb_sim_scenario.currentIndexChanged.connect(self._on_sim_scenario_changed)
        lay.addWidget(self.cmb_sim_scenario)

        sim_btns = QHBoxLayout()
        sim_btns.setSpacing(5)
        self.btn_sim_start = QPushButton("启动仿真源")
        self.btn_sim_start.setObjectName("SuccessBtn")
        self.btn_sim_start.clicked.connect(self._on_click_start_sim)
        self.btn_sim_stop = QPushButton("停止传感器")
        self.btn_sim_stop.clicked.connect(self.stop_imu_driver)
        sim_btns.addWidget(self.btn_sim_start, 1)
        sim_btns.addWidget(self.btn_sim_stop, 1)
        lay.addLayout(sim_btns)

        self.tilt_pad = VirtualTiltPad()
        self.tilt_pad.attitude_dragged.connect(self._on_virtual_pad_dragged)
        self.chk_pad_spring = QCheckBox("松开鼠标自动回水平 (弹簧归中)")
        self.chk_pad_spring.setChecked(True)
        self.chk_pad_spring.toggled.connect(self.tilt_pad.set_spring_return)
        lay.addWidget(self.tilt_pad)
        lay.addWidget(self.chk_pad_spring)
        return page

    def _build_imu_subtab_write_reg(self) -> QWidget:
        """子页 2：写寄存器 (0xFF 0xAA ADDR VL VH)，含参数寄存器、校准/系统指令寄存器与自定义写入。"""
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.setSpacing(5)

        sec1 = QLabel("① 参数配置寄存器写入 (自动解锁 0x69 → 写入 → 保存 0x00)")
        sec1.setObjectName("MutedHint")
        sec1.setWordWrap(True)
        lay.addWidget(sec1)

        form = QFormLayout()
        form.setSpacing(4)

        def _make_reg_row(options: list[tuple[str, int]], default_idx: int, reg_addr: int, label_cn: str):
            row = QHBoxLayout()
            row.setSpacing(4)
            cmb = self._configure_compact_combo(QComboBox(), popup_min_width=210)
            for text, val in options:
                cmb.addItem(text, val)
            cmb.setCurrentIndex(default_idx)
            btn = QPushButton("写入")
            btn.setFixedWidth(44)
            btn.clicked.connect(
                lambda: self._on_hw_write_single_reg(reg_addr, int(cmb.currentData()), label_cn, cmb.currentText())
            )
            row.addWidget(cmb, 1)
            row.addWidget(btn)
            return cmb, row

        self.cmb_hw_alg, r_alg = _make_reg_row(ALG_OPTIONS, 0, REG_AXIS6, "融合算法(0x24)")
        form.addRow("0x24 算法:", r_alg)

        self.cmb_hw_rrate, r_rrate = _make_reg_row(RRATE_OPTIONS, 8, REG_RRATE, "回传速率(0x03)")
        form.addRow("0x03 速率:", r_rrate)

        self.cmb_hw_bw, r_bw = _make_reg_row(BANDWIDTH_OPTIONS, 4, REG_BANDWIDTH, "滤波带宽(0x1F)")
        form.addRow("0x1F 带宽:", r_bw)

        self.cmb_hw_orient, r_ori = _make_reg_row(ORIENT_OPTIONS, 0, REG_ORIENT, "安装方向(0x23)")
        form.addRow("0x23 方向:", r_ori)

        self.cmb_hw_gyrocal, r_gcal = _make_reg_row(GYROCAL_OPTIONS, 0, REG_GYROCAL, "陀螺自动校准(0x63)")
        form.addRow("0x63 陀螺:", r_gcal)
        lay.addLayout(form)

        # 输出内容位掩码 RSW (0x02)
        rsw_lbl = QLabel("0x02 RSW 输出内容位掩码:")
        rsw_lbl.setObjectName("MutedHint")
        lay.addWidget(rsw_lbl)
        rsw_grid = QGridLayout()
        rsw_grid.setSpacing(3)
        self.rsw_checks: dict[int, QCheckBox] = {}
        default_rsw = {1, 2, 3, 4, 9}
        for idx, (name, bit) in enumerate(RSW_BIT_OPTIONS):
            chk = QCheckBox(name)
            chk.setChecked(bit in default_rsw)
            self.rsw_checks[bit] = chk
            rsw_grid.addWidget(chk, idx // 3, idx % 3)
        lay.addLayout(rsw_grid)

        rsw_btns = QHBoxLayout()
        rsw_btns.setSpacing(5)
        btn_apply_rsw = QPushButton("写 0x02 掩码")
        btn_apply_rsw.clicked.connect(self._on_hw_write_rsw)
        btn_apply_all = QPushButton("一键写入上述全部参数")
        btn_apply_all.setObjectName("PrimaryBtn")
        btn_apply_all.clicked.connect(self._on_hw_apply_all_imu)
        rsw_btns.addWidget(btn_apply_rsw)
        rsw_btns.addWidget(btn_apply_all, 1)
        lay.addLayout(rsw_btns)

        # ② 校准与系统控制指令寄存器 (0x01 CALSW / 0x00 SAVE)
        sec2 = QLabel("② 校准/控制寄存器写入 (0x01 CALSW / 0x00 SAVE)")
        sec2.setObjectName("MutedHint")
        lay.addWidget(sec2)

        cal_grid = QGridLayout()
        cal_grid.setSpacing(4)
        compact_btn_css = "QPushButton { padding: 5px 4px; font-size: 11px; }"
        b_6ax = QPushButton("切6轴+Z归零")
        b_6ax.setObjectName("PrimaryBtn")
        b_6ax.clicked.connect(self._on_imu_switch_6axis)
        b_acc = QPushButton("加计校准(01)")
        b_acc.clicked.connect(
            lambda: self._send_bwt_hw_tx([(CMD_CAL_ACCEL, 4.0), (CMD_CAL_NORMAL, 0.20)], "写 0x01=0x01 加速度计水平校准")
        )
        b_xy = QPushButton("XY归零(08)")
        b_xy.clicked.connect(
            lambda: self._send_bwt_hw_tx([(CMD_XY_ANGLE_REF, 2.5)], "写 0x01=0x08 XY 角度参考归零")
        )
        self.btn_mag_start = QPushButton("开始磁校(07)")
        self.btn_mag_start.clicked.connect(self._on_imu_start_mag_cal)
        self.btn_mag_finish = QPushButton("完成磁校保存")
        self.btn_mag_finish.setObjectName("SuccessBtn")
        self.btn_mag_finish.clicked.connect(self._on_imu_finish_mag_cal)
        b_exit_cal = QPushButton("退出校准(00)")
        b_exit_cal.clicked.connect(
            lambda: self._send_bwt_hw_tx([(CMD_CAL_NORMAL, 0.20)], "写 0x01=0x00 退出校准模式")
        )
        b_save = QPushButton("保存Flash(00)")
        b_save.clicked.connect(self._on_hw_save_flash)
        b_reboot = QPushButton("重启(00=FF)")
        b_reboot.clicked.connect(self._on_hw_reboot_imu)
        b_factory = QPushButton("恢复出厂(01)")
        b_factory.setObjectName("DangerBtn")
        b_factory.clicked.connect(self._on_hw_factory_reset)

        for idx, b in enumerate((
            b_6ax, b_acc, b_xy,
            self.btn_mag_start, self.btn_mag_finish, b_exit_cal,
            b_save, b_reboot, b_factory,
        )):
            b.setStyleSheet(compact_btn_css)
            b.setMinimumWidth(0)
            cal_grid.addWidget(b, idx // 3, idx % 3)
        for col in range(3):
            cal_grid.setColumnStretch(col, 1)
        lay.addLayout(cal_grid)

        # ③ 任意寄存器自定义写入（覆盖规格书全部可写寄存器）
        sec3 = QLabel("③ 自定义写寄存器 (0xFF 0xAA ADDR VL VH)")
        sec3.setObjectName("MutedHint")
        lay.addWidget(sec3)
        raw_w = QHBoxLayout()
        raw_w.setSpacing(4)
        self.edt_reg_w_addr = QLineEdit("0x24")
        self.edt_reg_w_addr.setPlaceholderText("地址如0x24")
        self.edt_reg_w_addr.setFixedWidth(74)
        self.edt_reg_w_val = QLineEdit("0x0001")
        self.edt_reg_w_val.setPlaceholderText("值如0x0001")
        btn_raw_w = QPushButton("写并保存")
        btn_raw_w.setFixedWidth(72)
        btn_raw_w.clicked.connect(self._on_hw_write_custom_reg)
        raw_w.addWidget(QLabel("地址:"))
        raw_w.addWidget(self.edt_reg_w_addr)
        raw_w.addWidget(QLabel("值:"))
        raw_w.addWidget(self.edt_reg_w_val, 1)
        raw_w.addWidget(btn_raw_w)
        lay.addLayout(raw_w)
        return page

    def _build_imu_subtab_read_reg(self) -> QWidget:
        """子页 3：读寄存器 (0xFF 0xAA 0x27 ADDR 0x00，无需解锁，返回 0x5F/0x71 并同步界面)。"""
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.setSpacing(5)

        hint = QLabel("发送 0xFF 0xAA 0x27 ADDR 0x00 读取硬件寄存器（无需解锁，兼容 11B 0x5F / 20B 0x71）")
        hint.setObjectName("MutedHint")
        hint.setWordWrap(True)
        hint.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
        lay.addWidget(hint)

        rgrid = QGridLayout()
        rgrid.setSpacing(4)
        compact_btn_css = "QPushButton { padding: 5px 4px; font-size: 11px; }"
        b_rcfg = QPushButton("读核心配置并同步界面")
        b_rcfg.setObjectName("PrimaryBtn")
        b_rcfg.clicked.connect(self._on_hw_read_imu_regs)
        b_roff = QPushButton("读加计/陀螺零偏(05~0A)")
        b_roff.clicked.connect(self._on_hw_read_imu_offsets)
        b_rmag = QPushButton("读磁场零偏/半径(0B/1C)")
        b_rmag.clicked.connect(self._on_hw_read_imu_mag_cal)
        b_rver = QPushButton("读固件版本/电量(2E/64)")
        b_rver.clicked.connect(self._on_hw_read_imu_status)

        for idx, b in enumerate((b_rcfg, b_roff, b_rmag, b_rver)):
            b.setStyleSheet(compact_btn_css)
            b.setMinimumWidth(0)
            rgrid.addWidget(b, idx // 2, idx % 2)
        rgrid.setColumnStretch(0, 1)
        rgrid.setColumnStretch(1, 1)
        lay.addLayout(rgrid)

        raw_r = QHBoxLayout()
        raw_r.setSpacing(4)
        self.edt_reg_r_addr = QLineEdit("0x02")
        self.edt_reg_r_addr.setPlaceholderText("起始地址如0x02")
        btn_raw_r = QPushButton("读取地址")
        btn_raw_r.setFixedWidth(72)
        btn_raw_r.clicked.connect(self._on_hw_read_custom_reg)
        btn_clr_r = QPushButton("清空")
        btn_clr_r.setFixedWidth(48)
        btn_clr_r.clicked.connect(lambda: self.txt_imu_reg_view.clear())
        raw_r.addWidget(QLabel("起始地址:"))
        raw_r.addWidget(self.edt_reg_r_addr, 1)
        raw_r.addWidget(btn_raw_r)
        raw_r.addWidget(btn_clr_r)
        lay.addLayout(raw_r)

        self.txt_imu_reg_view = QPlainTextEdit()
        self.txt_imu_reg_view.setReadOnly(True)
        self.txt_imu_reg_view.setFont(QFont(FONT_MONO, 8))
        self.txt_imu_reg_view.setMinimumHeight(185)
        self.txt_imu_reg_view.setMaximumHeight(240)
        self.txt_imu_reg_view.setPlaceholderText("点击上方按钮读取传感器寄存器后，此处实时显示地址、名称与原始值…")
        lay.addWidget(self.txt_imu_reg_view, 1)
        return page

    def _build_stage_hw_config_group(self) -> QGroupBox:
        """STM32 下位机接口切换、在线运动参数 (0x0A) 与电子围栏硬件坐标 (0x09) 配置。"""
        g = QGroupBox("STM32 下位机配置 (协议指令 0x09~0x0B，非寄存器)")
        lay = QVBoxLayout(g)
        lay.setContentsMargins(8, 12, 8, 8)
        lay.setSpacing(5)

        stage_row = QHBoxLayout()
        stage_row.setSpacing(4)
        stage_row.addWidget(QLabel("下位机:"))
        self.cmb_stage_driver = self._configure_compact_combo(QComboBox(), popup_min_width=230)
        self.cmb_stage_driver.addItem("数字孪生虚拟工作台 (默认仿真)", "virtual")
        self.cmb_stage_driver.addItem("STM32 协议桩 (离线帧仿真)", "reserved_stm32")
        self.cmb_stage_driver.addItem("STM32 实机 USB-CDC 串口", "real_stm32")
        self.cmb_stage_driver.currentIndexChanged.connect(self._on_switch_stage_driver)
        stage_row.addWidget(self.cmb_stage_driver, 1)
        lay.addLayout(stage_row)

        self.stm32_hw_row = QWidget()
        s_lay = QHBoxLayout(self.stm32_hw_row)
        s_lay.setContentsMargins(0, 0, 0, 0)
        s_lay.setSpacing(4)
        self.cmb_stm32_port = self._configure_compact_combo(QComboBox(), popup_min_width=230)
        btn_stm32_conn = QPushButton("连下位机")
        btn_stm32_conn.setObjectName("PrimaryBtn")
        btn_stm32_conn.setFixedWidth(72)
        btn_stm32_conn.clicked.connect(self._on_connect_real_stm32)
        btn_stm32_clr = QPushButton("清故障")
        btn_stm32_clr.setFixedWidth(58)
        btn_stm32_clr.clicked.connect(self._on_stage_clear_error)
        s_lay.addWidget(self.cmb_stm32_port, 1)
        s_lay.addWidget(btn_stm32_conn)
        s_lay.addWidget(btn_stm32_clr)
        self.stm32_hw_row.setVisible(False)
        lay.addWidget(self.stm32_hw_row)

        # 下位机运动参数配置 (CMD_SET_MOTION_CFG 0x0A)
        mgrid = QGridLayout()
        mgrid.setSpacing(4)
        self.spn_hw_vmax = QDoubleSpinBox()
        self.spn_hw_vmax.setRange(5.0, 100.0)
        self.spn_hw_vmax.setDecimals(1)
        self.spn_hw_vmax.setValue(self.mech.max_speed_mm_s)
        self.spn_hw_vmax.setSuffix("mm/s")
        self.spn_hw_acc = QDoubleSpinBox()
        self.spn_hw_acc.setRange(20.0, 1000.0)
        self.spn_hw_acc.setDecimals(0)
        self.spn_hw_acc.setValue(self.mech.max_accel_mm_s2)
        self.spn_hw_acc.setSuffix("mm/s²")
        self.spn_hw_step = QDoubleSpinBox()
        self.spn_hw_step.setRange(0.02, 1.00)
        self.spn_hw_step.setSingleStep(0.02)
        self.spn_hw_step.setDecimals(2)
        self.spn_hw_step.setValue(self.mech.interp_step_mm)
        self.spn_hw_step.setSuffix("mm")
        self.cmb_hw_xdir = self._configure_compact_combo(QComboBox(), popup_min_width=115)
        self.cmb_hw_xdir.addItem("X反向(-1)", -1)
        self.cmb_hw_xdir.addItem("X正向(+1)", 1)
        self.cmb_hw_ydir = self._configure_compact_combo(QComboBox(), popup_min_width=115)
        self.cmb_hw_ydir.addItem("Y反向(-1)", -1)
        self.cmb_hw_ydir.addItem("Y正向(+1)", 1)

        btn_sync_motion = QPushButton("下发运动参数(0x0A)")
        btn_sync_motion.clicked.connect(self._on_hw_apply_stage_motion_cfg)

        mgrid.addWidget(QLabel("限速:"), 0, 0)
        mgrid.addWidget(self.spn_hw_vmax, 0, 1)
        mgrid.addWidget(QLabel("加速:"), 0, 2)
        mgrid.addWidget(self.spn_hw_acc, 0, 3)
        mgrid.addWidget(QLabel("X向:"), 1, 0)
        mgrid.addWidget(self.cmb_hw_xdir, 1, 1)
        mgrid.addWidget(QLabel("Y向:"), 1, 2)
        mgrid.addWidget(self.cmb_hw_ydir, 1, 3)
        mgrid.addWidget(QLabel("步长:"), 2, 0)
        mgrid.addWidget(self.spn_hw_step, 2, 1)
        mgrid.addWidget(btn_sync_motion, 2, 2, 1, 2)
        mgrid.setColumnStretch(1, 1)
        mgrid.setColumnStretch(3, 1)
        lay.addLayout(mgrid)

        # 外边界电子围栏与内部禁区硬件坐标配置 (CMD_SET_SOFT_LIMIT 0x09)
        fgrid = QGridLayout()
        fgrid.setSpacing(4)
        f = self.mech.fence
        self.spn_f_minx = self._make_mm_spin(0.0, 190.0, f.min_x)
        self.spn_f_maxx = self._make_mm_spin(10.0, 200.0, f.max_x)
        self.spn_f_miny = self._make_mm_spin(0.0, 190.0, f.min_y)
        self.spn_f_maxy = self._make_mm_spin(10.0, 200.0, f.max_y)
        self.spn_k_x0 = self._make_mm_spin(0.0, 195.0, f.keepout_x0)
        self.spn_k_x1 = self._make_mm_spin(5.0, 200.0, f.keepout_x1)
        self.spn_k_y0 = self._make_mm_spin(0.0, 195.0, f.keepout_y0)
        self.spn_k_y1 = self._make_mm_spin(5.0, 200.0, f.keepout_y1)

        fgrid.addWidget(QLabel("外框X:"), 0, 0)
        fgrid.addWidget(self.spn_f_minx, 0, 1)
        fgrid.addWidget(self.spn_f_maxx, 0, 2)
        fgrid.addWidget(QLabel("外框Y:"), 1, 0)
        fgrid.addWidget(self.spn_f_miny, 1, 1)
        fgrid.addWidget(self.spn_f_maxy, 1, 2)
        fgrid.addWidget(QLabel("禁区X:"), 2, 0)
        fgrid.addWidget(self.spn_k_x0, 2, 1)
        fgrid.addWidget(self.spn_k_x1, 2, 2)
        fgrid.addWidget(QLabel("禁区Y:"), 3, 0)
        fgrid.addWidget(self.spn_k_y0, 3, 1)
        fgrid.addWidget(self.spn_k_y1, 3, 2)
        fgrid.setColumnStretch(1, 1)
        fgrid.setColumnStretch(2, 1)
        lay.addLayout(fgrid)

        btn_sync_fence = QPushButton("应用围栏坐标并同步至下位机 (0x09)")
        btn_sync_fence.setObjectName("SuccessBtn")
        btn_sync_fence.clicked.connect(self._on_hw_apply_fence_coords)
        lay.addWidget(btn_sync_fence)
        return g

    def _make_mm_spin(self, lo: float, hi: float, val: float) -> QDoubleSpinBox:
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setDecimals(1)
        sp.setValue(val)
        sp.setSuffix("mm")
        return sp

    def _build_safety_gesture_group(self) -> QGroupBox:
        g = QGroupBox("安全电子围栏与手势快捷开关")
        lay = QGridLayout(g)
        lay.setContentsMargins(8, 10, 8, 8)
        lay.setSpacing(5)

        self.chk_fence = QCheckBox("外边界围栏 [5~195mm]")
        self.chk_fence.setChecked(True)
        self.chk_fence.toggled.connect(self._on_fence_changed)

        self.chk_keepout = QCheckBox("中心禁入区 [80~120mm]")
        self.chk_keepout.setChecked(False)
        self.chk_keepout.toggled.connect(self._on_fence_changed)

        self.chk_gesture = QCheckBox("摇晃急停/旋腕切模式")
        self.chk_gesture.setChecked(True)
        self.chk_gesture.toggled.connect(lambda v: setattr(self.gesture, "enabled", v))

        self.chk_auto_zero_gest = QCheckBox("静置2秒自动姿态归零")
        self.chk_auto_zero_gest.setChecked(False)
        self.chk_auto_zero_gest.toggled.connect(lambda v: setattr(self.gesture, "allow_auto_level_zero", v))

        lay.addWidget(self.chk_fence, 0, 0)
        lay.addWidget(self.chk_keepout, 0, 1)
        lay.addWidget(self.chk_gesture, 1, 0)
        lay.addWidget(self.chk_auto_zero_gest, 1, 1)
        return g

    # -----------------------------------------------------------------------
    # 五模式专属面板 1：模式一 体感控制
    # -----------------------------------------------------------------------
    def _build_page_mode1_soma(self) -> QGroupBox:
        g = QGroupBox("模式一：体感控制与无级调速")
        lay = QVBoxLayout(g)
        lay.setSpacing(6)

        btns = QHBoxLayout()
        self.btn_m1_start = QPushButton("开启体感联动 (Space)")
        self.btn_m1_start.setObjectName("PrimaryBtn")
        self.btn_m1_start.clicked.connect(self._toggle_mode1_soma)
        btn_m1_clear = QPushButton("清除轨迹")
        btn_m1_clear.clicked.connect(self.ctrl_soma.clear_trail)
        btns.addWidget(self.btn_m1_start, 1)
        btns.addWidget(btn_m1_clear)
        lay.addLayout(btns)

        form = QFormLayout()
        form.setSpacing(5)
        self.cmb_m1_curve = QComboBox()
        self.cmb_m1_curve.addItems(["Smoothstep S型柔和曲线", "分段线性标准映射", "二次精细增强曲线"])
        self.cmb_m1_curve.currentIndexChanged.connect(self._sync_mode1_params)
        form.addRow("速度映射曲线:", self.cmb_m1_curve)

        self.spn_m1_deadzone = QDoubleSpinBox()
        self.spn_m1_deadzone.setRange(0.5, 10.0)
        self.spn_m1_deadzone.setSingleStep(0.5)
        self.spn_m1_deadzone.setValue(3.0)
        self.spn_m1_deadzone.setSuffix(" °")
        self.spn_m1_deadzone.valueChanged.connect(self._sync_mode1_params)
        form.addRow("防抖静止死区:", self.spn_m1_deadzone)

        self.spn_m1_lpf = QDoubleSpinBox()
        self.spn_m1_lpf.setRange(1.0, 20.0)
        self.spn_m1_lpf.setValue(6.0)
        self.spn_m1_lpf.setSuffix(" Hz")
        self.spn_m1_lpf.valueChanged.connect(self._sync_mode1_params)
        form.addRow("低通截止频率:", self.spn_m1_lpf)

        self.sld_m1_gain = QSlider(Qt.Horizontal)
        self.sld_m1_gain.setRange(20, 150)
        self.sld_m1_gain.setValue(100)
        self.lbl_m1_gain = QLabel("100%")
        self.sld_m1_gain.valueChanged.connect(self._sync_mode1_params)
        gain_row = QHBoxLayout()
        gain_row.addWidget(self.sld_m1_gain, 1)
        gain_row.addWidget(self.lbl_m1_gain)
        form.addRow("全局速度倍率:", gain_row)
        lay.addLayout(form)

        inv_row = QHBoxLayout()
        self.chk_m1_invx = QCheckBox("反向 X 轴")
        self.chk_m1_invy = QCheckBox("反向 Y 轴")
        self.chk_m1_invx.toggled.connect(lambda v: setattr(self.ctrl_soma, "invert_x", v))
        self.chk_m1_invy.toggled.connect(lambda v: setattr(self.ctrl_soma, "invert_y", v))
        inv_row.addWidget(self.chk_m1_invx)
        inv_row.addWidget(self.chk_m1_invy)
        lay.addLayout(inv_row)

        self.lbl_m1_zone = QLabel("当前速度区间：待机锁定")
        self.lbl_m1_zone.setWordWrap(True)
        self.lbl_m1_zone.setStyleSheet(f"color: {TC.CYAN}; font-weight: 600;")
        lay.addWidget(self.lbl_m1_zone)
        return g

    # -----------------------------------------------------------------------
    # 五模式专属面板 2：模式二 精密控制
    # -----------------------------------------------------------------------
    def _build_page_mode2_precision(self) -> QGroupBox:
        g = QGroupBox("模式二：精密微调与姿态点动控制")
        lay = QVBoxLayout(g)
        lay.setSpacing(6)

        self.btn_m2_enable = QPushButton("开启姿态精密微调 (Space)")
        self.btn_m2_enable.setObjectName("PrimaryBtn")
        self.btn_m2_enable.clicked.connect(self._toggle_mode2_precision)
        lay.addWidget(self.btn_m2_enable)

        form = QFormLayout()
        form.setSpacing(5)
        self.cmb_m2_sub = QComboBox()
        for sm in PrecisionSubMode:
            self.cmb_m2_sub.addItem(sm.value, sm)
        self.cmb_m2_sub.currentIndexChanged.connect(self._sync_mode2_params)
        form.addRow("微调操控方式:", self.cmb_m2_sub)

        self.cmb_m2_lock = QComboBox()
        for lk in AxisLockMode:
            self.cmb_m2_lock.addItem(lk.value, lk)
        self.cmb_m2_lock.currentIndexChanged.connect(self._sync_mode2_params)
        form.addRow("单轴防串扰锁:", self.cmb_m2_lock)

        self.cmb_m2_step = QComboBox()
        for st in [0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0]:
            self.cmb_m2_step.addItem(f"{st:.2f} mm", st)
        self.cmb_m2_step.setCurrentIndex(3)  # 默认 0.50 mm
        self.cmb_m2_step.currentIndexChanged.connect(self._sync_mode2_params)
        form.addRow("单拍脉冲步距:", self.cmb_m2_step)

        self.cmb_m2_snap = QComboBox()
        for sn in [(0.0, "关闭吸附"), (0.1, "0.10 mm 栅格"), (0.5, "0.50 mm 栅格"), (1.0, "1.00 mm 栅格")]:
            self.cmb_m2_snap.addItem(sn[1], sn[0])
        self.cmb_m2_snap.currentIndexChanged.connect(self._sync_mode2_params)
        form.addRow("坐标栅格吸附:", self.cmb_m2_snap)

        self.spn_m2_vmax = QDoubleSpinBox()
        self.spn_m2_vmax.setRange(0.5, 8.0)
        self.spn_m2_vmax.setValue(3.0)
        self.spn_m2_vmax.setSuffix(" mm/s")
        self.spn_m2_vmax.valueChanged.connect(self._sync_mode2_params)
        form.addRow("蠕动速度上限:", self.spn_m2_vmax)
        lay.addLayout(form)

        # 十字微步点动盘
        jog_grid = QGridLayout()
        btn_yp = QPushButton("▲ Y+")
        btn_yn = QPushButton("▼ Y-")
        btn_xn = QPushButton("◀ X-")
        btn_xp = QPushButton("X+ ▶")
        btn_set_zero = QPushButton("设为局部零点")
        btn_yp.clicked.connect(lambda: self.ctrl_prec.manual_jog("Y", 1))
        btn_yn.clicked.connect(lambda: self.ctrl_prec.manual_jog("Y", -1))
        btn_xn.clicked.connect(lambda: self.ctrl_prec.manual_jog("X", -1))
        btn_xp.clicked.connect(lambda: self.ctrl_prec.manual_jog("X", 1))
        btn_set_zero.clicked.connect(self._on_set_local_zero)
        jog_grid.addWidget(btn_yp, 0, 1)
        jog_grid.addWidget(btn_xn, 1, 0)
        jog_grid.addWidget(btn_set_zero, 1, 1)
        jog_grid.addWidget(btn_xp, 1, 2)
        jog_grid.addWidget(btn_yn, 2, 1)
        lay.addLayout(jog_grid)

        btn_go_zero = QPushButton("精准返回局部工件零点 (ΔX=0, ΔY=0)")
        btn_go_zero.clicked.connect(self.ctrl_prec.return_to_local_zero)
        lay.addWidget(btn_go_zero)

        self.lbl_m2_local = QLabel("局部相对坐标 ΔX: +0.000 mm | ΔY: +0.000 mm | 脉冲数: 0")
        self.lbl_m2_local.setWordWrap(True)
        self.lbl_m2_local.setFont(QFont(FONT_MONO, 9))
        self.lbl_m2_local.setStyleSheet(f"color: {TC.PURPLE};")
        lay.addWidget(self.lbl_m2_local)
        return g

    # -----------------------------------------------------------------------
    # 五模式专属面板 3：模式三 示教再现
    # -----------------------------------------------------------------------
    def _build_page_mode3_teach(self) -> QGroupBox:
        g = QGroupBox("模式三：示教录制与多倍速轨迹再现")
        lay = QVBoxLayout(g)
        lay.setSpacing(6)

        rec_row = QHBoxLayout()
        self.btn_m3_rec = QPushButton("● 开始录制")
        self.btn_m3_rec.setObjectName("DangerBtn")
        self.btn_m3_rec_pause = QPushButton("暂停/继续")
        self.btn_m3_rec_stop = QPushButton("■ 结束录制")
        self.btn_m3_rec.clicked.connect(self.ctrl_teach.start_recording)
        self.btn_m3_rec_pause.clicked.connect(self.ctrl_teach.pause_recording)
        self.btn_m3_rec_stop.clicked.connect(self.ctrl_teach.finish_recording)
        rec_row.addWidget(self.btn_m3_rec)
        rec_row.addWidget(self.btn_m3_rec_pause)
        rec_row.addWidget(self.btn_m3_rec_stop)
        lay.addLayout(rec_row)

        edit_row = QHBoxLayout()
        btn_smooth = QPushButton("轨迹平滑去噪")
        btn_trim = QPushButton("首尾裁剪(5%~95%)")
        btn_smooth.clicked.connect(self._on_m3_smooth)
        btn_trim.clicked.connect(self._on_m3_trim)
        edit_row.addWidget(btn_smooth)
        edit_row.addWidget(btn_trim)
        lay.addLayout(edit_row)

        # SQLite 示教轨迹库列表
        lay.addWidget(QLabel("SQLite 示教程序库:"))
        self.lst_teach_db = QListWidget()
        self.lst_teach_db.setMaximumHeight(96)
        lay.addWidget(self.lst_teach_db)

        db_btns = QGridLayout()
        b_save_db = QPushButton("存入数据库")
        b_load_db = QPushButton("加载选中")
        b_del_db = QPushButton("删除选中")
        b_csv_io = QPushButton("导出/导入CSV")
        b_save_db.clicked.connect(self._on_m3_save_db)
        b_load_db.clicked.connect(self._on_m3_load_db)
        b_del_db.clicked.connect(self._on_m3_delete_db)
        b_csv_io.clicked.connect(self._on_m3_csv_menu)
        db_btns.addWidget(b_save_db, 0, 0)
        db_btns.addWidget(b_load_db, 0, 1)
        db_btns.addWidget(b_del_db, 1, 0)
        db_btns.addWidget(b_csv_io, 1, 1)
        lay.addLayout(db_btns)

        # 回放参数与启动
        play_opt = QHBoxLayout()
        play_opt.addWidget(QLabel("回放倍速:"))
        self.cmb_m3_speed = QComboBox()
        for sp in [(0.5, "0.5x 慢速复核"), (1.0, "1.0x 原速再现"), (1.5, "1.5x 加速"), (2.0, "2.0x 二倍速")]:
            self.cmb_m3_speed.addItem(sp[1], sp[0])
        self.cmb_m3_speed.setCurrentIndex(1)
        play_opt.addWidget(self.cmb_m3_speed, 1)
        lay.addLayout(play_opt)

        chk_row = QHBoxLayout()
        self.chk_m3_rev = QCheckBox("反向执行")
        self.chk_m3_loop = QCheckBox("循环再现")
        chk_row.addWidget(self.chk_m3_rev)
        chk_row.addWidget(self.chk_m3_loop)
        lay.addLayout(chk_row)

        play_btns = QHBoxLayout()
        btn_play = QPushButton("▶ 自动再现")
        btn_play.setObjectName("SuccessBtn")
        btn_p_pause = QPushButton("暂停/继续")
        btn_p_stop = QPushButton("停止")
        btn_play.clicked.connect(self._on_m3_start_playback)
        btn_p_pause.clicked.connect(self.ctrl_teach.toggle_pause_playback)
        btn_p_stop.clicked.connect(self.ctrl_teach.stop_all)
        play_btns.addWidget(btn_play)
        play_btns.addWidget(btn_p_pause)
        play_btns.addWidget(btn_p_stop)
        lay.addLayout(play_btns)

        self.lbl_m3_err = QLabel("复现误差分析: RMSE=-- mm | Max=-- mm")
        self.lbl_m3_err.setWordWrap(True)
        self.lbl_m3_err.setFont(QFont(FONT_MONO, 9))
        self.lbl_m3_err.setStyleSheet(f"color: {TC.SUCCESS};")
        lay.addWidget(self.lbl_m3_err)
        return g

    # -----------------------------------------------------------------------
    # 五模式专属面板 4：模式四 智能绘图
    # -----------------------------------------------------------------------
    def _build_page_mode4_drawing(self) -> QGroupBox:
        g = QGroupBox("模式四：空中体感绘图与几何规整")
        lay = QVBoxLayout(g)
        lay.setSpacing(6)

        r1 = QHBoxLayout()
        self.btn_m4_draw = QPushButton("开始空中绘图 (Space)")
        self.btn_m4_draw.setObjectName("PrimaryBtn")
        btn_m4_end = QPushButton("结束落笔")
        self.btn_m4_draw.clicked.connect(self._toggle_mode4_air_draw)
        btn_m4_end.clicked.connect(self.ctrl_draw.stop_air_drawing)
        r1.addWidget(self.btn_m4_draw, 1)
        r1.addWidget(btn_m4_end)
        lay.addLayout(r1)

        r2 = QHBoxLayout()
        btn_center = QPushButton("笔尖归中心")
        btn_clear = QPushButton("清空画布")
        btn_center.clicked.connect(self.ctrl_draw.reset_pen_center)
        btn_clear.clicked.connect(self.ctrl_draw.clear_canvas)
        r2.addWidget(btn_center)
        r2.addWidget(btn_clear)
        lay.addLayout(r2)

        r3 = QHBoxLayout()
        btn_recog = QPushButton("识别与规整 (R)")
        btn_recog.setObjectName("SuccessBtn")
        btn_auto = QPushButton("自动绘制下发 (A)")
        btn_auto.setObjectName("PrimaryBtn")
        btn_recog.clicked.connect(self._on_m4_recognize)
        btn_auto.clicked.connect(self._on_m4_auto_execute)
        r3.addWidget(btn_recog)
        r3.addWidget(btn_auto)
        lay.addLayout(r3)

        self.chk_m4_autop = QCheckBox("静止 0.35s 自动抬笔分段")
        self.chk_m4_autop.setChecked(True)
        self.chk_m4_autop.toggled.connect(lambda v: setattr(self.ctrl_draw, "auto_pen_lift", v))
        self.chk_m4_link = QCheckBox("手绘过程实时联动工作台")
        self.chk_m4_link.toggled.connect(lambda v: setattr(self.ctrl_draw, "link_stage_live", v))
        lay.addWidget(self.chk_m4_autop)
        lay.addWidget(self.chk_m4_link)

        # B样条平滑与几何变换滑条
        grid = QGridLayout()
        grid.setVerticalSpacing(4)
        self.sld_m4_spd, self.lbl_m4_spd = self._make_slider_row(grid, 0, "绘制速度", 10, 60, 32, "mm/s")
        self.sld_m4_smooth, self.lbl_m4_smooth = self._make_slider_row(grid, 1, "B样条平滑", 0, 100, 25, "%")
        self.sld_m4_scale, self.lbl_m4_scale = self._make_slider_row(grid, 2, "图案缩放", 50, 180, 100, "%")
        self.sld_m4_rot, self.lbl_m4_rot = self._make_slider_row(grid, 3, "图案旋转", -90, 90, 0, "°")
        self.sld_m4_dx, self.lbl_m4_dx = self._make_slider_row(grid, 4, "平移 ΔX", -50, 50, 0, "mm")
        self.sld_m4_dy, self.lbl_m4_dy = self._make_slider_row(grid, 5, "平移 ΔY", -50, 50, 0, "mm")
        lay.addLayout(grid)

        for sld in (
            self.sld_m4_spd,
            self.sld_m4_smooth,
            self.sld_m4_scale,
            self.sld_m4_rot,
            self.sld_m4_dx,
            self.sld_m4_dy,
        ):
            sld.valueChanged.connect(self._on_m4_transform_changed)

        self.lbl_m4_result = QLabel("识别结论：等待绘制笔迹后点击『识别与规整』")
        self.lbl_m4_result.setWordWrap(True)
        self.lbl_m4_result.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Minimum)
        self.lbl_m4_result.setMinimumHeight(34)
        self.lbl_m4_result.setStyleSheet(f"color: {TC.SUCCESS}; font-weight: 600;")
        lay.addWidget(self.lbl_m4_result)
        return g

    def _make_slider_row(
        self,
        grid: QGridLayout,
        row: int,
        title: str,
        lo: int,
        hi: int,
        val: int,
        unit: str,
    ) -> tuple[QSlider, QLabel]:
        lbl_t = QLabel(title)
        lbl_t.setObjectName("MutedHint")
        sld = QSlider(Qt.Horizontal)
        sld.setRange(lo, hi)
        sld.setValue(val)
        lbl_v = QLabel(f"{val}{unit}")
        lbl_v.setFixedWidth(52)
        lbl_v.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        sld.valueChanged.connect(lambda v, lb=lbl_v, u=unit: lb.setText(f"{v}{u}"))
        grid.addWidget(lbl_t, row, 0)
        grid.addWidget(sld, row, 1)
        grid.addWidget(lbl_v, row, 2)
        return sld, lbl_v

    # -----------------------------------------------------------------------
    # 五模式专属面板 5：模式五 自动运行
    # -----------------------------------------------------------------------
    def _build_page_mode5_auto(self) -> QGroupBox:
        g = QGroupBox("模式五：预设标准轨迹与 G-Code 自动运行")
        lay = QVBoxLayout(g)
        lay.setSpacing(6)

        self.m5_tabs = QTabWidget()

        # 子页签 1：参数化标准轨迹库
        p_tab = QWidget()
        pf = QFormLayout(p_tab)
        pf.setContentsMargins(6, 6, 6, 6)
        pf.setSpacing(5)
        self.cmb_m5_preset = QComboBox()
        self.cmb_m5_preset.addItems(PRESET_CATALOG)
        pf.addRow("预设轨迹:", self.cmb_m5_preset)

        c_row = QHBoxLayout()
        self.spn_m5_cx = QDoubleSpinBox()
        self.spn_m5_cy = QDoubleSpinBox()
        for sp in (self.spn_m5_cx, self.spn_m5_cy):
            sp.setRange(15.0, 185.0)
            sp.setValue(100.0)
        c_row.addWidget(self.spn_m5_cx)
        c_row.addWidget(self.spn_m5_cy)
        pf.addRow("中心 X/Y:", c_row)

        self.spn_m5_radius = QDoubleSpinBox()
        self.spn_m5_radius.setRange(10.0, 90.0)
        self.spn_m5_radius.setValue(55.0)
        self.spn_m5_radius.setSuffix(" mm")
        pf.addRow("特征半径:", self.spn_m5_radius)

        self.spn_m5_param2 = QDoubleSpinBox()
        self.spn_m5_param2.setRange(3.0, 16.0)
        self.spn_m5_param2.setDecimals(1)
        self.spn_m5_param2.setValue(6.0)
        pf.addRow("边数/圈数:", self.spn_m5_param2)

        self.spn_m5_rot = QDoubleSpinBox()
        self.spn_m5_rot.setRange(-180.0, 180.0)
        self.spn_m5_rot.setValue(0.0)
        self.spn_m5_rot.setSuffix(" °")
        pf.addRow("旋转角度:", self.spn_m5_rot)

        self.spn_m5_spd = QDoubleSpinBox()
        self.spn_m5_spd.setRange(5.0, 60.0)
        self.spn_m5_spd.setValue(32.0)
        self.spn_m5_spd.setSuffix(" mm/s")
        pf.addRow("运行速度:", self.spn_m5_spd)

        btn_gen_preset = QPushButton("生成预设轨迹规划")
        btn_gen_preset.clicked.connect(self._on_m5_generate_preset)
        pf.addRow(btn_gen_preset)
        self.m5_tabs.addTab(p_tab, "参数化轨迹库")

        # 子页签 2：G-Code 脚本编程
        g_tab = QWidget()
        gl = QVBoxLayout(g_tab)
        gl.setContentsMargins(6, 6, 6, 6)
        gl.setSpacing(5)
        self.txt_gcode = QPlainTextEdit()
        self.txt_gcode.setPlainText(DEFAULT_DEMO_GCODE)
        self.txt_gcode.setFont(QFont(FONT_MONO, 9))
        self.txt_gcode.setMaximumHeight(145)
        btn_parse_gc = QPushButton("解析 G00/G01/G02/G03 脚本")
        btn_parse_gc.clicked.connect(self._on_m5_parse_gcode)
        gl.addWidget(self.txt_gcode)
        gl.addWidget(btn_parse_gc)
        self.m5_tabs.addTab(g_tab, "G-Code 脚本")

        lay.addWidget(self.m5_tabs)

        for w in (
            self.cmb_m5_preset,
            self.spn_m5_cx,
            self.spn_m5_cy,
            self.spn_m5_radius,
            self.spn_m5_param2,
            self.spn_m5_rot,
            self.spn_m5_spd,
        ):
            if isinstance(w, QComboBox):
                w.currentIndexChanged.connect(self._on_m5_generate_preset)
            else:
                w.valueChanged.connect(self._on_m5_generate_preset)

        loop_row = QHBoxLayout()
        loop_row.addWidget(QLabel("循环次数 (0=无限):"))
        self.spn_m5_loops = QSpinBox()
        self.spn_m5_loops.setRange(0, 99)
        self.spn_m5_loops.setValue(1)
        loop_row.addWidget(self.spn_m5_loops)
        lay.addLayout(loop_row)

        run_row1 = QHBoxLayout()
        btn_m5_run = QPushButton("▶ 连续自动运行")
        btn_m5_run.setObjectName("SuccessBtn")
        btn_m5_step = QPushButton("单步执行")
        btn_m5_run.clicked.connect(lambda: self.ctrl_auto.start_auto(self.spn_m5_loops.value()))
        btn_m5_step.clicked.connect(self.ctrl_auto.step_single)
        run_row1.addWidget(btn_m5_run, 1)
        run_row1.addWidget(btn_m5_step)
        lay.addLayout(run_row1)

        run_row2 = QHBoxLayout()
        btn_m5_pause = QPushButton("暂停")
        btn_m5_resume = QPushButton("继续")
        btn_m5_stop = QPushButton("停止")
        btn_m5_pause.clicked.connect(self.ctrl_auto.executor.pause)
        btn_m5_resume.clicked.connect(self.ctrl_auto.executor.resume)
        btn_m5_stop.clicked.connect(self.ctrl_auto.executor.stop)
        run_row2.addWidget(btn_m5_pause)
        run_row2.addWidget(btn_m5_resume)
        run_row2.addWidget(btn_m5_stop)
        lay.addLayout(run_row2)

        self.bar_m5_prog = QProgressBar()
        self.bar_m5_prog.setRange(0, 100)
        self.bar_m5_prog.setValue(0)
        lay.addWidget(self.bar_m5_prog)
        return g

    # =======================================================================
    # 中部：3D 姿态 + 数字孪生画布 + 6 指标卡 + 双通道示波器
    # =======================================================================
    def _build_center_workspace(self) -> QWidget:
        panel = QWidget()
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)

        top_split = QSplitter(Qt.Horizontal)
        g_3d = QGroupBox("BWT901CL 九轴传感器三维实时姿态")
        l_3d = QVBoxLayout(g_3d)
        l_3d.setContentsMargins(5, 8, 5, 5)
        self.widget_3d = Bwt901cl3DWidget()
        l_3d.addWidget(self.widget_3d)

        g_canvas = QGroupBox("双滚珠丝杠 XY 工作平台数字孪生监控 (200 × 200 mm)")
        l_cv = QVBoxLayout(g_canvas)
        l_cv.setContentsMargins(5, 8, 5, 5)
        self.canvas = XYDigitalTwinCanvas()
        l_cv.addWidget(self.canvas)

        top_split.addWidget(g_3d)
        top_split.addWidget(g_canvas)
        top_split.setSizes([340, 740])
        lay.addWidget(top_split, 6)

        # 6 路核心遥测数字指标卡
        card_row = QHBoxLayout()
        card_row.setSpacing(6)
        self.card_roll = TelemetryCard("Roll 横滚角", "°", TC.ROLL)
        self.card_pitch = TelemetryCard("Pitch 俯仰角", "°", TC.PITCH)
        self.card_yaw = TelemetryCard("Yaw 航向角", "°", TC.YAW)
        self.card_x = TelemetryCard("工作台 X (开环)", "mm", TC.WARNING)
        self.card_y = TelemetryCard("工作台 Y (开环)", "mm", TC.WARNING)
        self.card_spd = TelemetryCard("滑台合成速度", "mm/s", TC.SUCCESS)
        for c in (
            self.card_roll,
            self.card_pitch,
            self.card_yaw,
            self.card_x,
            self.card_y,
            self.card_spd,
        ):
            card_row.addWidget(c)
        lay.addLayout(card_row, 0)

        g_scope = QGroupBox("实时多通道姿态角 / 速度 / 加速度 / 角速度波形")
        l_sc = QVBoxLayout(g_scope)
        l_sc.setContentsMargins(5, 8, 5, 5)
        self.scope = DualRealtimeScope(window_seconds=8.0)
        l_sc.addWidget(self.scope)
        lay.addWidget(g_scope, 4)
        return panel

    # =======================================================================
    # 右侧：模式状态摘要 + 下位机预留接口协议监视器 + 系统日志
    # =======================================================================
    def _build_right_monitor(self) -> QWidget:
        box = QWidget()
        box.setFixedWidth(328)
        lay = QVBoxLayout(box)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)

        g_summary = QGroupBox("当前模式运行摘要")
        g_summary.setMinimumHeight(176)
        sl = QVBoxLayout(g_summary)
        sl.setContentsMargins(8, 10, 8, 8)
        sl.setSpacing(4)
        self.lbl_mode_headline = QLabel("--")
        self.lbl_mode_headline.setStyleSheet(f"font-size: 14px; font-weight: 700; color: {TC.PRIMARY};")
        self.lbl_mode_desc = QLabel("--")
        self.lbl_mode_desc.setWordWrap(True)
        self.lbl_mode_desc.setMinimumHeight(32)
        self.lbl_mode_desc.setObjectName("MutedHint")
        self.lbl_stage_state = QLabel("工作台状态：空闲就绪")
        self.lbl_stage_state.setStyleSheet(f"color: {TC.WARNING}; font-weight: 600;")
        self.lbl_mode_metrics = QLabel("--\n--\n--")
        self.lbl_mode_metrics.setWordWrap(True)
        self.lbl_mode_metrics.setMinimumHeight(58)
        self.lbl_mode_metrics.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        self.lbl_mode_metrics.setFont(QFont(FONT_MONO, 9))
        sl.addWidget(self.lbl_mode_headline)
        sl.addWidget(self.lbl_mode_desc)
        sl.addWidget(self.lbl_stage_state)
        sl.addWidget(self.lbl_mode_metrics)
        lay.addWidget(g_summary, 0)

        g_proto = QGroupBox("下位机预留接口指令流 (0xAA..0xFF)")
        pl = QVBoxLayout(g_proto)
        pl.setContentsMargins(6, 8, 6, 6)
        self.txt_proto_monitor = QPlainTextEdit()
        self.txt_proto_monitor.setReadOnly(True)
        self.txt_proto_monitor.setMaximumBlockCount(250)
        self.txt_proto_monitor.setFont(QFont(FONT_MONO, 8))
        pl.addWidget(self.txt_proto_monitor)
        lay.addWidget(g_proto, 5)

        g_log = QGroupBox("系统事件与安全日志")
        ll = QVBoxLayout(g_log)
        ll.setContentsMargins(6, 8, 6, 6)
        self.txt_sys_log = QPlainTextEdit()
        self.txt_sys_log.setReadOnly(True)
        self.txt_sys_log.setMaximumBlockCount(400)
        self.txt_sys_log.setFont(QFont(FONT_MONO, 8))
        ll.addWidget(self.txt_sys_log)
        lay.addWidget(g_log, 4)
        return box

    # =======================================================================
    # 菜单栏与全局快捷键
    # =======================================================================
    def _build_menus(self) -> None:
        m_file = self.menuBar().addMenu("文件(&F)")
        self._add_action(m_file, "导出画布高清截图 (PNG)…", self._export_screenshot_dialog, "Ctrl+E")
        self._add_action(m_file, "导出智能绘图轨迹 (JSON)…", self._export_drawing_json, "Ctrl+S")
        m_file.addSeparator()
        self._add_action(m_file, "退出系统", self.close, "Ctrl+Q")

        m_help = self.menuBar().addMenu("帮助(&H)")
        self._add_action(m_help, "五种工作模式与快捷键说明", self._show_help_dialog, "F1")

    def _add_action(self, menu, title: str, callback, shortcut: Optional[str] = None) -> QAction:
        act = QAction(title, self)
        if shortcut:
            act.setShortcut(QKeySequence(shortcut))
        act.triggered.connect(callback)
        menu.addAction(act)
        return act

    def _bind_shortcuts(self) -> None:
        for btn in self.findChildren(QAbstractButton):
            btn.setFocusPolicy(Qt.NoFocus)

        shortcuts = [
            ("1", lambda: self.switch_work_mode(WorkMode.SOMATOSENSORY)),
            ("2", lambda: self.switch_work_mode(WorkMode.PRECISION)),
            ("3", lambda: self.switch_work_mode(WorkMode.TEACH_PLAYBACK)),
            ("4", lambda: self.switch_work_mode(WorkMode.SMART_DRAWING)),
            ("5", lambda: self.switch_work_mode(WorkMode.AUTO_PRESET)),
            ("Space", self._on_space_toggle),
            ("Z", self.calibrate_software_zero),
            ("H", self._on_stage_home),
            ("R", self._on_m4_recognize),
            ("A", self._on_m4_auto_execute),
            ("Escape", self.trigger_emergency_stop),
        ]
        for key, fn in shortcuts:
            sc = QShortcut(QKeySequence(key), self)
            sc.setContext(Qt.ApplicationShortcut)
            sc.activated.connect(fn)

    # =======================================================================
    # 模式切换与安全控制核心方法
    # =======================================================================
    def _halt_all_mode_motions(self) -> None:
        self.ctrl_soma.stop()
        self.ctrl_prec.stop()
        self.ctrl_teach.stop_all()
        self.ctrl_draw.stop_air_drawing()
        self.ctrl_draw.executor.stop()
        self.ctrl_auto.executor.stop()
        self._refresh_mode_toggle_labels()

    def switch_work_mode(self, mode: WorkMode) -> None:
        self._halt_all_mode_motions()
        self.current_mode = mode
        if mode in self.mode_buttons:
            self.mode_buttons[mode].setChecked(True)
        # 动态收缩隐藏模式页，消除短页面底部空白与高页面撑大问题
        for i in range(self.mode_stack.count()):
            w = self.mode_stack.widget(i)
            if i == int(mode):
                w.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
            else:
                w.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.mode_stack.setCurrentIndex(int(mode))
        self.mode_stack.adjustSize()
        if hasattr(self, "left_tabs"):
            self.left_tabs.setCurrentIndex(0)
        self.lbl_mode_headline.setText(MODE_NAMES[mode])
        self.lbl_mode_desc.setText(MODE_SHORT_DESC[mode])
        self.lbl_sb_mode.setText(f"当前模式：{MODE_NAMES[mode]}")
        self.append_log(f"已切换至【{MODE_NAMES[mode]}】")
        self._sync_canvas_scene()

    def trigger_emergency_stop(self) -> None:
        self._halt_all_mode_motions()
        self.stage.emergency_stop()
        self.append_log("【急停触发】已立即中止所有运动并锁定当前模式输出！")

    def _on_stage_home(self) -> None:
        self._halt_all_mode_motions()
        self.stage.home()
        self.append_log("已下发工作台双轴回零指令 (CMD_HOME 0x01)")

    def calibrate_software_zero(self) -> None:
        s = self.last_sample
        if s is None:
            self.append_log("尚未收到传感器姿态样本，无法采集软件零点")
            return
        from ..protocol.bwt901cl import euler_zyx_to_quat
        raw_q = euler_zyx_to_quat(s.raw_roll, s.raw_pitch, s.raw_yaw)
        self.calibrator.capture_zero(s.raw_roll, s.raw_pitch, s.raw_yaw, raw_q)
        self.append_log(
            f"已完成软件姿态相对零点校准 (基准 R={s.raw_roll:+.1f}°, P={s.raw_pitch:+.1f}°, Y={s.raw_yaw:+.1f}°)"
        )

    def clear_software_zero(self) -> None:
        self.calibrator.clear_zero()
        self.append_log("已清除软件相对零位偏移，恢复绝对传感器姿态角")

    def _on_space_toggle(self) -> None:
        if self.current_mode == WorkMode.SOMATOSENSORY:
            self._toggle_mode1_soma()
        elif self.current_mode == WorkMode.PRECISION:
            self._toggle_mode2_precision()
        elif self.current_mode == WorkMode.SMART_DRAWING:
            self._toggle_mode4_air_draw()

    # =======================================================================
    # 传感器与下位机预留驱动切换
    # =======================================================================
    def _refresh_serial_ports(self) -> None:
        self.cmb_imu_port.clear()
        self.cmb_stm32_port.clear()
        ports = scan_serial_ports()
        if not ports:
            self.cmb_imu_port.addItem("未检测到串口", "")
            self.cmb_stm32_port.addItem("未检测到串口", "")
        else:
            for dev, label in ports:
                self.cmb_imu_port.addItem(label, dev)
                self.cmb_stm32_port.addItem(label, dev)

    def stop_imu_driver(self) -> None:
        if self.imu_driver is not None:
            self.imu_driver.stop_driver()
            self.imu_driver = None

    def start_sim_imu(self, scenario: SimScenario = SimScenario.CRUISE_MULTISPEED) -> None:
        self.stop_imu_driver()
        idx = self.cmb_sim_scenario.findData(scenario)
        if idx >= 0:
            self.cmb_sim_scenario.blockSignals(True)
            self.cmb_sim_scenario.setCurrentIndex(idx)
            self.cmb_sim_scenario.blockSignals(False)
        drv = SimImuDriver(self.imu_ring, self.calibrator, scenario=scenario, parent=self)
        self._attach_and_start_imu(drv)

    def _on_click_start_sim(self) -> None:
        sc = self.cmb_sim_scenario.currentData() or SimScenario.CRUISE_MULTISPEED
        self.start_sim_imu(sc)

    def _on_sim_scenario_changed(self) -> None:
        sc = self.cmb_sim_scenario.currentData()
        if isinstance(self.imu_driver, SimImuDriver) and isinstance(sc, SimScenario):
            self.imu_driver.set_scenario(sc)
            self.append_log(f"仿真剧本已切换为：{sc.value}")

    def _on_virtual_pad_dragged(self, roll: float, pitch: float) -> None:
        if isinstance(self.imu_driver, SimImuDriver):
            if self.imu_driver.scenario != SimScenario.MANUAL_PAD:
                self.imu_driver.set_scenario(SimScenario.MANUAL_PAD)
                idx = self.cmb_sim_scenario.findData(SimScenario.MANUAL_PAD)
                if idx >= 0:
                    self.cmb_sim_scenario.blockSignals(True)
                    self.cmb_sim_scenario.setCurrentIndex(idx)
                    self.cmb_sim_scenario.blockSignals(False)
            self.imu_driver.set_manual_attitude(roll, pitch, 0.0)

    def _on_connect_real_imu(self) -> None:
        port = self.cmb_imu_port.currentData()
        if not port:
            QMessageBox.warning(self, "未选择端口", "请先接入 BWT901CL (Type-C 或蓝牙虚拟串口) 并点击刷新！")
            return
        baud = int(self.cmb_imu_baud.currentData() or IMU_FIXED_BAUD)
        self.stop_imu_driver()
        drv = SerialImuDriver(self.imu_ring, self.calibrator, port=port, baudrate=baud, parent=self)
        self._attach_and_start_imu(drv)

    def _attach_and_start_imu(self, drv: BaseImuDriver) -> None:
        self.imu_ring.clear()
        self.imu_driver = drv
        drv.sample_received.connect(self._on_imu_sample_queued)
        drv.connection_changed.connect(lambda ok, msg: self.append_log(msg))
        drv.alert_raised.connect(lambda msg: self.append_log(f"⚠ {msg}"))
        drv.register_snapshot.connect(self._on_imu_register_snapshot)
        drv.start()

    def _on_imu_sample_queued(self, sample: ImuSample) -> None:
        self._imu_queue.append(sample)

    def _send_bwt_hw_tx(
        self,
        cmds: list[tuple[bytes, float]],
        title: str,
        save_at_end: bool = True,
    ) -> None:
        if self.imu_driver is None or not isinstance(self.imu_driver, SerialImuDriver):
            self.append_log(f"当前为仿真传感器源，无需发送硬件指令『{title}』（可直接用顶部『姿态软归零』）")
            return
        tx = build_config_transaction(cmds) if save_at_end else build_unlock_transaction(cmds)
        done_msg = f"硬件指令已完成：{title}"
        if self.imu_driver.send_transaction(tx, done_message=done_msg):
            flow = "解锁 -> 写入 -> 保存" if save_at_end else "解锁 -> 写入"
            self.append_log(f"已启动 BWT901CL 硬件指令事务：{title}（{flow}）")

    def _on_imu_switch_6axis(self) -> None:
        self._send_bwt_hw_tx(
            [(CMD_ALG_6AXIS, 0.25), (CMD_ZERO_YAW_6AXIS, 0.40)],
            "切换 6 轴模式并航向归零",
            save_at_end=True,
        )

    def _on_imu_start_mag_cal(self) -> None:
        if self.imu_driver is None or not isinstance(self.imu_driver, SerialImuDriver):
            self.append_log("当前未连接实机传感器，无法启动磁力计球面校准")
            return
        self.imu_driver.suspend_aux_poll = True
        self._send_bwt_hw_tx(
            [(CMD_CAL_MAG_SPHERE, 0.25)],
            "开始磁力计三维球面校准（请远离金属/电脑并绕 X/Y/Z 轴各慢转 360°，完成后点『完成磁校准』）",
            save_at_end=False,
        )

    def _on_imu_finish_mag_cal(self) -> None:
        if self.imu_driver is None or not isinstance(self.imu_driver, SerialImuDriver):
            self.append_log("当前未连接实机传感器，无法完成磁力计校准")
            return
        self.imu_driver.suspend_aux_poll = False
        self._send_bwt_hw_tx(
            [(CMD_CAL_NORMAL, 0.25)],
            "完成磁力计球面校准并写入 Flash 保存",
            save_at_end=True,
        )

    def _on_hw_write_single_reg(self, reg_addr: int, value: int, label_cn: str, text: str) -> None:
        self._send_bwt_hw_tx(
            [(build_write_reg(reg_addr, value), 0.25)],
            f"写入 {label_cn} -> {text}",
            save_at_end=True,
        )

    def _on_hw_write_rsw(self) -> None:
        mask = 0
        for bit, chk in self.rsw_checks.items():
            if chk.isChecked():
                mask |= 1 << bit
        self._send_bwt_hw_tx(
            [(build_write_reg(REG_RSW, mask), 0.25)],
            f"写入输出内容位掩码 RSW=0x{mask:04X}",
            save_at_end=True,
        )

    def _on_hw_apply_all_imu(self) -> None:
        mask = 0
        for bit, chk in self.rsw_checks.items():
            if chk.isChecked():
                mask |= 1 << bit
        cmds = [
            (build_write_reg(REG_AXIS6, int(self.cmb_hw_alg.currentData())), 0.20),
            (build_write_reg(REG_RRATE, int(self.cmb_hw_rrate.currentData())), 0.20),
            (build_write_reg(REG_BANDWIDTH, int(self.cmb_hw_bw.currentData())), 0.20),
            (build_write_reg(REG_ORIENT, int(self.cmb_hw_orient.currentData())), 0.20),
            (build_write_reg(REG_GYROCAL, int(self.cmb_hw_gyrocal.currentData())), 0.20),
            (build_write_reg(REG_RSW, mask), 0.20),
        ]
        self._send_bwt_hw_tx(cmds, "批量写入传感器全部硬件配置并保存 Flash", save_at_end=True)

    def _on_hw_write_custom_reg(self) -> None:
        try:
            addr = int(self.edt_reg_w_addr.text().strip(), 0)
            val = int(self.edt_reg_w_val.text().strip(), 0)
        except ValueError:
            QMessageBox.warning(self, "格式错误", "请输入十六进制或十进制整数，例如地址 0x24，数值 0x0001。")
            return
        if not (0 <= addr <= 0xFF and 0 <= val <= 0xFFFF):
            QMessageBox.warning(self, "范围越界", "寄存器地址需在 0x00~0xFF，数值需在 0x0000~0xFFFF。")
            return
        name = REGISTER_NAME_MAP.get(addr, f"REG_0x{addr:02X}")
        self._send_bwt_hw_tx(
            [(build_write_reg(addr, val), 0.25)],
            f"自定义写寄存器 0x{addr:02X}({name}) = 0x{val:04X}",
            save_at_end=True,
        )

    def _request_imu_reg_reads(self, addrs: list[int], title: str) -> None:
        if self.imu_driver is None or not isinstance(self.imu_driver, SerialImuDriver):
            self.append_log(f"当前未连接实机传感器，无法执行『{title}』")
            self.txt_imu_reg_view.appendPlainText(f"[离线提示] 请先在『连接与链路』连接实机串口后再读取。")
            return
        self._pending_read_addrs = set(addrs)
        steps = [(build_read_reg(a), 0.14) for a in addrs]
        if self.imu_driver.send_transaction(steps, done_message=f"读寄存器请求已发送：{title}"):
            addr_txt = "/".join(f"0x{a:02X}" for a in addrs)
            self.append_log(f"正在读取传感器寄存器 ({addr_txt})…")

    def _on_hw_read_imu_regs(self) -> None:
        self._request_imu_reg_reads([REG_RSW, REG_BANDWIDTH, REG_ORIENT, REG_GYROCAL], "核心配置寄存器")

    def _on_hw_read_imu_offsets(self) -> None:
        self._request_imu_reg_reads([REG_AXOFFSET, REG_GXOFFSET], "加计/陀螺零偏寄存器")

    def _on_hw_read_imu_mag_cal(self) -> None:
        self._request_imu_reg_reads([REG_HXOFFSET, REG_HXR], "磁场零偏与半径寄存器")

    def _on_hw_read_imu_status(self) -> None:
        self._request_imu_reg_reads([REG_VERSION, REG_BATTERY], "固件版本与电池寄存器")

    def _on_hw_read_custom_reg(self) -> None:
        try:
            addr = int(self.edt_reg_r_addr.text().strip(), 0)
        except ValueError:
            QMessageBox.warning(self, "格式错误", "请输入有效寄存器地址，例如 0x02 或 0x24。")
            return
        if not (0 <= addr <= 0xFF):
            QMessageBox.warning(self, "范围越界", "寄存器地址需在 0x00~0xFF。")
            return
        self._request_imu_reg_reads([addr], f"自定义读取 0x{addr:02X}")

    def _on_imu_register_snapshot(self, reg_start: int, regs: tuple[int, ...]) -> None:
        pending = getattr(self, "_pending_read_addrs", None)
        if not pending or reg_start not in pending:
            return
        pending.discard(reg_start)

        ts = time.strftime("%H:%M:%S")
        lines = [f"[{ts}] 回读起始 0x{reg_start:02X} ({len(regs)} 项):"]
        for offset, signed_val in enumerate(regs):
            addr = reg_start + offset
            uval = signed_val & 0xFFFF
            rname = REGISTER_NAME_MAP.get(addr, "")
            extra = ""
            if addr == REG_AXIS6:
                extra = " [6轴]" if (uval & 0xFF) == 1 else " [9轴]"
            elif addr == REG_BATTERY and uval > 0:
                extra = f" [{uval / 100.0:.2f}V]"
            if rname or offset < 4:
                lines.append(f"  0x{addr:02X} {rname:<18} = 0x{uval:04X} ({signed_val:+d}){extra}")
        self.txt_imu_reg_view.appendPlainText("\n".join(lines))

        # 若命中核心配置寄存器，自动同步回填【写寄存器】页的下拉框与 RSW 勾选框
        if reg_start == REG_RSW and len(regs) >= 2:
            rsw, rrate = regs[0] & 0xFFFF, regs[1] & 0xFFFF
            self.append_log(f"[读寄存器] RSW(0x02)=0x{rsw:04X}, RRATE(0x03)=0x{rrate:02X}")
            for bit, chk in self.rsw_checks.items():
                chk.setChecked(bool(rsw & (1 << bit)))
            idx = self.cmb_hw_rrate.findData(rrate)
            if idx >= 0:
                self.cmb_hw_rrate.setCurrentIndex(idx)
        elif reg_start == REG_BANDWIDTH and len(regs) >= 1:
            bw = regs[0] & 0xFF
            self.append_log(f"[读寄存器] BW(0x1F)=0x{bw:02X}")
            idx = self.cmb_hw_bw.findData(bw)
            if idx >= 0:
                self.cmb_hw_bw.setCurrentIndex(idx)
            if len(regs) >= 6:
                orient, alg = regs[4] & 0xFF, regs[5] & 0xFF
                for cmb, val in ((self.cmb_hw_orient, orient), (self.cmb_hw_alg, alg)):
                    i2 = cmb.findData(val)
                    if i2 >= 0:
                        cmb.setCurrentIndex(i2)
        elif reg_start == REG_ORIENT and len(regs) >= 2:
            orient, alg = regs[0] & 0xFF, regs[1] & 0xFF
            alg_txt = "6轴" if alg == 1 else "9轴"
            self.append_log(f"[读寄存器] ORIENT(0x23)={orient}, AXIS6(0x24)={alg}({alg_txt})")
            for cmb, val in ((self.cmb_hw_orient, orient), (self.cmb_hw_alg, alg)):
                idx = cmb.findData(val)
                if idx >= 0:
                    cmb.setCurrentIndex(idx)
        elif reg_start == REG_GYROCAL and len(regs) >= 1:
            gcal = regs[0] & 0xFF
            self.append_log(f"[读寄存器] GYROCAL(0x63)={gcal}")
            idx = self.cmb_hw_gyrocal.findData(gcal)
            if idx >= 0:
                self.cmb_hw_gyrocal.setCurrentIndex(idx)
        else:
            self.append_log(f"[读寄存器] 0x{reg_start:02X} 回读完成，详情见【读寄存器】快照区")

    def _on_hw_save_flash(self) -> None:
        self._send_bwt_hw_tx([(CMD_SAVE, 0.20)], "保存当前配置至传感器 Flash", save_at_end=False)

    def _on_hw_reboot_imu(self) -> None:
        self._send_bwt_hw_tx([(CMD_REBOOT, 0.30)], "软件重启传感器模块", save_at_end=False)

    def _on_hw_factory_reset(self) -> None:
        reply = QMessageBox.question(
            self,
            "恢复出厂设置确认",
            "确定将 BWT901CL 恢复为出厂默认配置吗？（将清除已保存的校准与速率配置）",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply == QMessageBox.Yes:
            self._send_bwt_hw_tx([(CMD_FACTORY_RESET, 0.40)], "恢复传感器出厂默认设置", save_at_end=False)

    def _on_hw_apply_stage_motion_cfg(self) -> None:
        vmax = float(self.spn_hw_vmax.value())
        acc = float(self.spn_hw_acc.value())
        step = float(self.spn_hw_step.value())
        xdir = int(self.cmb_hw_xdir.currentData() or 1)
        ydir = int(self.cmb_hw_ydir.currentData() or 1)
        self.mech.max_speed_mm_s = vmax
        self.mech.max_accel_mm_s2 = acc
        self.mech.interp_step_mm = step
        self.stage.set_motion_config(vmax, acc, step, xdir, ydir)
        self.append_log(f"已更新并下发下位机运动参数 (0x0A)：Vmax={vmax:.1f}mm/s, Acc={acc:.0f}mm/s², Step={step:.2f}mm")

    def _on_hw_apply_fence_coords(self) -> None:
        f = self.mech.fence
        f.min_x = min(self.spn_f_minx.value(), self.spn_f_maxx.value() - 5.0)
        f.max_x = max(self.spn_f_maxx.value(), f.min_x + 5.0)
        f.min_y = min(self.spn_f_miny.value(), self.spn_f_maxy.value() - 5.0)
        f.max_y = max(self.spn_f_maxy.value(), f.min_y + 5.0)
        f.keepout_x0 = min(self.spn_k_x0.value(), self.spn_k_x1.value())
        f.keepout_x1 = max(self.spn_k_x0.value(), self.spn_k_x1.value())
        f.keepout_y0 = min(self.spn_k_y0.value(), self.spn_k_y1.value())
        f.keepout_y1 = max(self.spn_k_y0.value(), self.spn_k_y1.value())
        self.chk_fence.setText(f"外边界围栏 [{f.min_x:.0f}~{f.max_x:.0f}mm]")
        self.chk_keepout.setText(f"中心禁入区 [{f.keepout_x0:.0f}~{f.keepout_x1:.0f}mm]")
        self.stage.sync_soft_limits()
        self.canvas.update()
        self.append_log(
            f"已同步电子围栏 (0x09)：外框[{f.min_x:.0f},{f.max_x:.0f}]×[{f.min_y:.0f},{f.max_y:.0f}]，"
            f"禁区[{f.keepout_x0:.0f},{f.keepout_x1:.0f}]×[{f.keepout_y0:.0f},{f.keepout_y1:.0f}]"
        )

    def _on_switch_stage_driver(self) -> None:
        self._halt_all_mode_motions()
        cur_x, cur_y = self.stage.telemetry.x_mm, self.stage.telemetry.y_mm
        key = self.cmb_stage_driver.currentData()
        self.stm32_hw_row.setVisible(key == "real_stm32")
        if key == "real_stm32":
            self._refresh_serial_ports()
            self.stage = self.real_stm32_stage
            port = self.cmb_stm32_port.currentData() or ""
            if port:
                _, msg = self.stage.connect(port, 115200)
            else:
                msg = "已切换至【STM32 实机 USB-CDC 串口】，请接入控制板后点击『连下位机』"
        elif key == "reserved_stm32":
            self.real_stm32_stage.disconnect()
            self.stage = self.reserved_stm32_stage
            _, msg = self.stage.connect("RESERVED_STM32_USB_CDC", 115200)
        else:
            self.real_stm32_stage.disconnect()
            self.stage = self.virtual_stage
            _, msg = self.stage.connect("virtual://xy-stage", 115200)

        if isinstance(self.stage, VirtualStageDriver) and key != "real_stm32":
            self.stage.set_position_immediate(cur_x, cur_y)

        # 更新各模式控制器持有的抽象下位机接口引用
        for ctrl in (
            self.ctrl_soma,
            self.ctrl_prec,
            self._teach_soma_helper,
            self.ctrl_teach,
            self.ctrl_draw,
            self.ctrl_draw.executor,
            self.ctrl_auto,
            self.ctrl_auto.executor,
        ):
            ctrl.stage = self.stage
        self._last_logged_cmd_count = 0
        self.txt_proto_monitor.clear()
        self.append_log(msg)

    def _on_connect_real_stm32(self) -> None:
        self._refresh_serial_ports()
        port = self.cmb_stm32_port.currentData() or ""
        if not port:
            QMessageBox.warning(self, "未检测到端口", "请先通过 USB 线连接 STM32F407 控制板！")
            return
        self.stage = self.real_stm32_stage
        ok, msg = self.stage.connect(port, 115200)
        self.append_log(msg if ok else f"⚠ {msg}")

    def _on_stage_clear_error(self) -> None:
        self.stage.clear_error()
        self.append_log("已下发下位机故障复位清除指令 (CMD_CLEAR_ERROR 0x0B)")

    def _on_fence_changed(self) -> None:
        self.mech.fence.enabled = self.chk_fence.isChecked()
        self.mech.fence.keepout_enabled = self.chk_keepout.isChecked()
        self.stage.sync_soft_limits()
        self.canvas.update()

    # =======================================================================
    # 各模式交互槽函数
    # =======================================================================
    def _refresh_mode_toggle_labels(self) -> None:
        self.btn_m1_start.setText("■ 暂停体感联动 (Space)" if self.ctrl_soma.active else "开启体感联动 (Space)")
        self.btn_m2_enable.setText("■ 暂停姿态微调 (Space)" if self.ctrl_prec.active else "开启姿态精密微调 (Space)")
        self.btn_m4_draw.setText("■ 暂停空中绘图 (Space)" if self.ctrl_draw.drawing_enabled else "开始空中绘图 (Space)")

    def _toggle_mode1_soma(self) -> None:
        if self.ctrl_soma.active:
            self.ctrl_soma.stop()
        else:
            self._sync_mode1_params()
            self.ctrl_soma.start()
        self._refresh_mode_toggle_labels()

    def _sync_mode1_params(self) -> None:
        style_map = {0: 1, 1: 0, 2: 2}
        gain = self.sld_m1_gain.value() / 100.0
        self.lbl_m1_gain.setText(f"{self.sld_m1_gain.value()}%")
        self.ctrl_soma.set_params(
            deadzone_deg=self.spn_m1_deadzone.value(),
            lpf_hz=self.spn_m1_lpf.value(),
            speed_gain=gain,
            curve_style=style_map.get(self.cmb_m1_curve.currentIndex(), 1),
        )

    def _toggle_mode2_precision(self) -> None:
        if self.ctrl_prec.active:
            self.ctrl_prec.stop()
        else:
            self._sync_mode2_params()
            self.ctrl_prec.start()
        self._refresh_mode_toggle_labels()

    def _sync_mode2_params(self) -> None:
        self.ctrl_prec.sub_mode = self.cmb_m2_sub.currentData() or PrecisionSubMode.PULSE_STEP
        self.ctrl_prec.axis_lock = self.cmb_m2_lock.currentData() or AxisLockMode.DOMINANT
        self.ctrl_prec.step_size_mm = float(self.cmb_m2_step.currentData() or 0.5)
        self.ctrl_prec.grid_snap_mm = float(self.cmb_m2_snap.currentData() or 0.0)
        self.ctrl_prec.fine_max_speed_mm_s = self.spn_m2_vmax.value()

    def _on_set_local_zero(self) -> None:
        ox, oy = self.ctrl_prec.set_local_zero()
        self.append_log(f"模式二：已将当前位置 ({ox:.2f}, {oy:.2f}) mm 设为局部工件零点")

    # ---- 模式三 ----
    def _refresh_teach_db_list(self) -> None:
        self.lst_teach_db.clear()
        for rec in self.repo.list_records():
            item = QListWidgetItem(
                f"#{rec.rec_id} {rec.name} ({rec.duration_s:.1f}s / {rec.length_mm:.0f}mm)"
            )
            item.setData(Qt.UserRole, rec.rec_id)
            self.lst_teach_db.addItem(item)
        if self.lst_teach_db.count() > 0:
            self.lst_teach_db.setCurrentRow(0)

    def _on_m3_smooth(self) -> None:
        n = self.ctrl_teach.smooth_recorded_trajectory(window=7)
        self.append_log(f"已对示教轨迹执行零相位平滑去噪 ({n} 点)" if n else "当前示教点数过少，无需平滑")

    def _on_m3_trim(self) -> None:
        n = self.ctrl_teach.trim_trajectory_range(5.0, 95.0)
        self.append_log(f"已裁剪示教轨迹首尾各 5% 区间，剩余 {n} 点")

    def _on_m3_save_db(self) -> None:
        if len(self.ctrl_teach.recorded_points) < 2:
            QMessageBox.information(self, "无轨迹", "请先录制一段示教轨迹再保存！")
            return
        name, ok = QInputDialog.getText(
            self,
            "保存示教程序",
            "请输入示教轨迹名称：",
            text=f"示教轨迹_{time.strftime('%H%M%S')}",
        )
        if ok and name.strip():
            rec_id = self.repo.save_record(name.strip(), self.ctrl_teach.recorded_points)
            self._refresh_teach_db_list()
            self.append_log(f"已将示教轨迹存入 SQLite 数据库 (ID=#{rec_id})")

    def _on_m3_load_db(self) -> None:
        item = self.lst_teach_db.currentItem()
        if item is None:
            return
        rec_id = int(item.data(Qt.UserRole))
        summary, pts = self.repo.load_record(rec_id)
        if summary and pts:
            self.ctrl_teach.load_points(pts)
            self.append_log(f"已加载示教程序『{summary.name}』：{summary.point_count} 点，长 {summary.length_mm:.1f} mm")

    def _on_m3_delete_db(self) -> None:
        item = self.lst_teach_db.currentItem()
        if item is None:
            return
        rec_id = int(item.data(Qt.UserRole))
        self.repo.delete_record(rec_id)
        self._refresh_teach_db_list()
        self.append_log(f"已从 SQLite 库删除示教记录 #{rec_id}")

    def _on_m3_csv_menu(self) -> None:
        if len(self.ctrl_teach.recorded_points) >= 2:
            out_path = RECORDS_DIR / f"teach_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            export_teach_csv(out_path, self.ctrl_teach.recorded_points)
            self.append_log(f"已导出当前示教轨迹至 CSV：{out_path.name}")
        else:
            path, _ = QFileDialog.getOpenFileName(self, "导入示教 CSV", str(RECORDS_DIR), "CSV (*.csv)")
            if path:
                pts = import_teach_csv(path)
                self.ctrl_teach.load_points(pts)
                self.append_log(f"已从 CSV 导入 {len(pts)} 个示教点")

    def _on_m3_start_playback(self) -> None:
        if len(self.ctrl_teach.recorded_points) < 2 and self.lst_teach_db.count() > 0:
            self._on_m3_load_db()
        spd = float(self.cmb_m3_speed.currentData() or 1.0)
        self.ctrl_teach.start_playback(
            speed_factor=spd,
            reverse=self.chk_m3_rev.isChecked(),
            loop=self.chk_m3_loop.isChecked(),
        )

    # ---- 模式四 ----
    def _toggle_mode4_air_draw(self) -> None:
        if self.ctrl_draw.drawing_enabled:
            self.ctrl_draw.stop_air_drawing()
        else:
            self.ctrl_draw.start_air_drawing()
        self._refresh_mode_toggle_labels()

    def _on_m4_recognize(self) -> None:
        if self.current_mode != WorkMode.SMART_DRAWING:
            return
        res = self.ctrl_draw.recognize_latest(
            speed_mm_s=float(self.sld_m4_spd.value()),
            smooth_pct=float(self.sld_m4_smooth.value()),
            scale_pct=float(self.sld_m4_scale.value()),
            rotate_deg=float(self.sld_m4_rot.value()),
            dx_mm=float(self.sld_m4_dx.value()),
            dy_mm=float(self.sld_m4_dy.value()),
        )
        if res is not None:
            plan = self.ctrl_draw.current_plan
            seg_n = len(plan.segments) if plan else 0
            self.lbl_m4_result.setText(
                f"识别结论：{res.kind_cn} (置信度 {res.confidence*100:.0f}%)\n"
                f"{res.description}\n规划：{seg_n} 条插补指令"
            )

    def _on_m4_transform_changed(self) -> None:
        if self.ctrl_draw.recognized is None:
            return
        plan = self.ctrl_draw.apply_adjustment(
            speed_mm_s=float(self.sld_m4_spd.value()),
            smooth_pct=float(self.sld_m4_smooth.value()),
            scale_pct=float(self.sld_m4_scale.value()),
            rotate_deg=float(self.sld_m4_rot.value()),
            dx_mm=float(self.sld_m4_dx.value()),
            dy_mm=float(self.sld_m4_dy.value()),
        )
        if plan and self.ctrl_draw.recognized:
            self.lbl_m4_result.setText(
                f"识别结论：{self.ctrl_draw.recognized.kind_cn}\n"
                f"规划：{len(plan.segments)} 段 | 路程 {plan.cutting_length_mm:.1f} mm | 约 {plan.estimated_time_s:.1f}s"
            )

    def _on_m4_auto_execute(self) -> None:
        if self.current_mode != WorkMode.SMART_DRAWING:
            return
        if self.ctrl_draw.current_plan is None:
            self._on_m4_recognize()
        if self.ctrl_draw.start_auto_draw():
            self._refresh_mode_toggle_labels()
            self.append_log("模式四：启动规整图形自动绘制任务")

    # ---- 模式五 ----
    def _on_m5_generate_preset(self) -> None:
        plan = self.ctrl_auto.build_preset(
            preset_name=self.cmb_m5_preset.currentText(),
            center_x=self.spn_m5_cx.value(),
            center_y=self.spn_m5_cy.value(),
            radius_mm=self.spn_m5_radius.value(),
            secondary=self.spn_m5_param2.value(),
            rotate_deg=self.spn_m5_rot.value(),
            speed_mm_s=self.spn_m5_spd.value(),
        )
        for w in plan.warnings:
            self.append_log(f"预设规划提示：{w}")

    def _on_m5_parse_gcode(self) -> None:
        plan = self.ctrl_auto.build_from_gcode(
            self.txt_gcode.toPlainText(),
            default_speed=self.spn_m5_spd.value(),
        )
        self.append_log(
            f"G-Code 解析成功：共 {len(plan.segments)} 段插补指令，加工路程 {plan.cutting_length_mm:.1f} mm"
        )

    # =======================================================================
    # 主定时器循环（30 Hz：消费传感器队列 -> 手势 -> 当前模式控制器 -> 下位机仿真/轮询 -> 刷 UI）
    # =======================================================================
    def _on_main_tick(self) -> None:
        now = time.perf_counter()
        wall_dt = max(0.002, min(0.12, now - self._last_tick_t))
        self._last_tick_t = now

        # 1. 消费本帧到达的全部 IMU 样本
        samples: list[ImuSample] = []
        while self._imu_queue:
            samples.append(self._imu_queue.popleft())

        for idx, s in enumerate(samples):
            sub_dt = wall_dt / max(1, len(samples))
            self.last_sample = s

            # 跨模式快捷手势识别
            gev = self.gesture.update(s)
            if gev is not None:
                self._handle_gesture_event(gev)

            # 投递给当前激活模式
            if self.current_mode == WorkMode.SOMATOSENSORY:
                self.ctrl_soma.update(s, sub_dt)
            elif self.current_mode == WorkMode.PRECISION:
                self.ctrl_prec.update(s, sub_dt)
            elif self.current_mode == WorkMode.TEACH_PLAYBACK and self.ctrl_teach.state == TeachState.RECORDING:
                self.ctrl_teach.update(s, sub_dt)
            elif self.current_mode == WorkMode.SMART_DRAWING:
                self.ctrl_draw.update(s, sub_dt)

            if idx % 2 == 0:
                self.scope.push_sample(s, self.stage.telemetry.speed_mm_s)

        # 2. 不依赖 IMU 新样本到达的周期推进（模式三回放、模式四自动绘制、模式五自动运行、下位机轮询）
        if self.current_mode == WorkMode.TEACH_PLAYBACK and self.ctrl_teach.state == TeachState.PLAYING:
            self.ctrl_teach.update(self.last_sample, wall_dt)
        elif self.current_mode == WorkMode.SMART_DRAWING and not samples:
            self.ctrl_draw.executor.tick(wall_dt)
        elif self.current_mode == WorkMode.AUTO_PRESET:
            self.ctrl_auto.update(wall_dt)

        tel = self.stage.poll(wall_dt)

        # 3. 刷新全部可视化与指标卡
        self._refresh_visuals(tel)

    def _handle_gesture_event(self, gev) -> None:
        self.append_log(f"【手势触发】{gev.gesture.value} — {gev.detail}")
        if gev.gesture == GestureType.SHAKE_STOP:
            self.trigger_emergency_stop()
        elif gev.gesture == GestureType.LEVEL_HOLD_CAL:
            self.calibrate_software_zero()
        elif gev.gesture == GestureType.ROTATE_CW:
            nxt = WorkMode((int(self.current_mode) + 1) % len(WorkMode))
            self.switch_work_mode(nxt)
        elif gev.gesture == GestureType.ROTATE_CCW:
            self.switch_work_mode(WorkMode.PRECISION)

    def _refresh_visuals(self, tel) -> None:
        s = self.last_sample
        if s is not None:
            self.widget_3d.update_state(
                quat=s.quat,
                roll=s.roll,
                pitch=s.pitch,
                yaw=s.yaw,
                vx=tel.vx_mm_s,
                vy=tel.vy_mm_s,
                battery_v=s.battery_v,
                temp_c=s.temp_c,
                rate_hz=self.imu_ring.rate_hz,
                zero_calibrated=self.calibrator.is_calibrated,
                connected=True,
            )
            self.card_roll.set_value(f"{s.roll:+6.2f}")
            self.card_pitch.set_value(f"{s.pitch:+6.2f}")
            self.card_yaw.set_value(f"{s.yaw:+6.2f}")

        self.card_x.set_value(f"{tel.x_mm:6.2f}")
        self.card_y.set_value(f"{tel.y_mm:6.2f}")
        self.card_spd.set_value(f"{tel.speed_mm_s:5.1f}")
        self.lbl_stage_state.setText(f"工作台状态：{tel.state_text}")

        # 模式专属动态文本
        if self.current_mode == WorkMode.SOMATOSENSORY:
            out = self.ctrl_soma.last_output
            self.lbl_m1_zone.setText(f"当前速度区间：{out.speed_zone}")
            self.lbl_mode_metrics.setText(
                f"滤波倾角: R={out.filtered_roll:+.1f}°, P={out.filtered_pitch:+.1f}°\n"
                f"指令速度: Vx={out.vx_mm_s:+.1f}, Vy={out.vy_mm_s:+.1f} mm/s\n"
                f"累计轨迹点: {len(self.ctrl_soma.trail)}"
            )
        elif self.current_mode == WorkMode.PRECISION:
            lx, ly = self.ctrl_prec.local_coords
            self.lbl_m2_local.setText(
                f"局部 ΔX:{lx:+7.3f} | ΔY:{ly:+7.3f} mm | 步进:{self.ctrl_prec.step_count}"
            )
            self.lbl_mode_metrics.setText(
                f"操控子模式: {self.ctrl_prec.sub_mode.value}\n"
                f"防串扰锁: {self.ctrl_prec.axis_lock.value}\n"
                f"理论脉冲当量: {self.mech.pulse_equiv_um:.3f} μm/pulse"
            )
        elif self.current_mode == WorkMode.TEACH_PLAYBACK:
            rep = self.ctrl_teach.error_report
            self.lbl_m3_err.setText(f"复现误差: RMSE={rep.rmse_mm:.3f} mm | Max={rep.max_error_mm:.3f} mm")
            self.lbl_mode_metrics.setText(
                f"状态: {self.ctrl_teach.state.value}\n"
                f"采样点数: {len(self.ctrl_teach.recorded_points)} ({self.ctrl_teach.duration_s:.1f}s)\n"
                f"跟踪RMSE: {rep.rmse_mm:.3f} mm"
            )
        elif self.current_mode == WorkMode.SMART_DRAWING:
            ex = self.ctrl_draw.executor
            rec_name = self.ctrl_draw.recognized.kind_cn if self.ctrl_draw.recognized else "未识别"
            self.lbl_mode_metrics.setText(
                f"空中笔尖: ({self.ctrl_draw.pen_x:.1f}, {self.ctrl_draw.pen_y:.1f}) {'[落笔]' if self.ctrl_draw.pen_down else '[抬笔]'}\n"
                f"笔画段数: {len(self.ctrl_draw.all_strokes())} | 规整图元: {rec_name}\n"
                f"自动绘制进度: {ex.seg_index + 1 if ex.running else 0}/{ex.total_segments}"
            )
        elif self.current_mode == WorkMode.AUTO_PRESET:
            ex = self.ctrl_auto.executor
            pct = int(round(ex.progress_ratio * 100)) if ex.running else 0
            self.bar_m5_prog.setValue(pct)
            plan = self.ctrl_auto.current_plan
            p_title = plan.title if plan else "--"
            self.lbl_mode_metrics.setText(
                f"当前程序: {p_title}\n"
                f"插补段进度: {max(0, ex.seg_index + 1) if ex.running else 0}/{ex.total_segments}\n"
                f"已完成轮次: {ex.loops_completed}"
            )

        self._sync_canvas_scene()
        self.scope.refresh_view()
        self._flush_protocol_monitor()

        imu_short = f"IMU {self.imu_ring.rate_hz:.0f}Hz" if s is not None else "IMU 未连"
        stage_short = "虚拟台" if self.stage.is_virtual else ("STM32实机" if getattr(self.stage, "enable_physical_serial", False) else "STM32桩")
        if hasattr(self, "lbl_quick_hw"):
            proto_tag = ""
            if isinstance(self.imu_driver, SerialImuDriver):
                proto_tag = f"({self.imu_driver.port})"
            elif isinstance(self.imu_driver, SimImuDriver):
                proto_tag = "(仿真)"
            self.lbl_quick_hw.setText(f"{imu_short}{proto_tag} | 下位机: {stage_short}")

        imu_tag = f"IMU在线 {self.imu_ring.rate_hz:.0f}Hz" if s is not None else "IMU未连接"
        if self.imu_driver is not None:
            p_diag = self.imu_driver.parser.diag
            imu_tag += f" (帧:{p_diag.valid_frames} 错:{p_diag.checksum_errors})"
        self.lbl_sb_diag.setText(f"{imu_tag} | 下位机: {stage_short}")

    def _sync_canvas_scene(self) -> None:
        tel = self.stage.telemetry
        pos = (tel.x_mm, tel.y_mm)
        alert = tel.fence_reason if tel.fence_triggered else ""

        if self.current_mode == WorkMode.SOMATOSENSORY:
            self.canvas.set_scene_data(
                MODE_NAMES[self.current_mode],
                pos,
                self.mech.fence,
                stage_trail=self.ctrl_soma.trail,
                fence_alert=alert,
            )
        elif self.current_mode == WorkMode.PRECISION:
            self.canvas.set_scene_data(
                MODE_NAMES[self.current_mode],
                pos,
                self.mech.fence,
                stage_trail=self.ctrl_prec.trail,
                local_zero=self.ctrl_prec.work_origin,
                fence_alert=alert,
            )
        elif self.current_mode == WorkMode.TEACH_PLAYBACK:
            ref = self.ctrl_teach.reference_xy
            self.canvas.set_scene_data(
                MODE_NAMES[self.current_mode],
                pos,
                self.mech.fence,
                raw_strokes=[ref] if len(ref) >= 2 else (),
                stage_trail=self.ctrl_teach.playback_trace,
                fence_alert=alert,
            )
        elif self.current_mode == WorkMode.SMART_DRAWING:
            plan_segs = self.ctrl_draw.current_plan.segments if self.ctrl_draw.current_plan else ()
            self.canvas.set_scene_data(
                MODE_NAMES[self.current_mode],
                pos,
                self.mech.fence,
                raw_strokes=self.ctrl_draw.all_strokes(),
                ideal_path=self.ctrl_draw.transformed_points,
                plan_segments=plan_segs,
                pen_pos=(self.ctrl_draw.pen_x, self.ctrl_draw.pen_y),
                pen_down=self.ctrl_draw.pen_down,
                fence_alert=alert,
            )
        elif self.current_mode == WorkMode.AUTO_PRESET:
            plan = self.ctrl_auto.current_plan
            self.canvas.set_scene_data(
                MODE_NAMES[self.current_mode],
                pos,
                self.mech.fence,
                ideal_path=plan.preview_points if plan else (),
                plan_segments=plan.segments if plan else (),
                stage_trail=self.ctrl_auto.execution_trace,
                fence_alert=alert,
            )

    def _flush_protocol_monitor(self) -> None:
        cmds = list(self.stage.command_log)
        if len(cmds) == self._last_logged_cmd_count:
            return
        new_items = cmds[self._last_logged_cmd_count:] if len(cmds) > self._last_logged_cmd_count else cmds[-5:]
        self._last_logged_cmd_count = len(cmds)
        for rec in new_items:
            ts = time.strftime("%H:%M:%S", time.localtime(rec.timestamp))
            self.txt_proto_monitor.appendPlainText(f"[{ts}] {rec.summary}\n  HEX: {rec.reserved_hex}")

    # =======================================================================
    # 日志、导出、帮助与优雅退出
    # =======================================================================
    def append_log(self, message: str) -> None:
        ts = time.strftime("%H:%M:%S")
        if hasattr(self, "txt_sys_log"):
            self.txt_sys_log.appendPlainText(f"[{ts}] {message}")

    def capture_window_png(self, path: Path | str) -> bool:
        return self.grab().toImage().save(str(path))

    def _export_screenshot_dialog(self) -> None:
        default_p = SCREENSHOTS_DIR / f"xy_system_{time.strftime('%Y%m%d_%H%M%S')}.png"
        path, _ = QFileDialog.getSaveFileName(self, "保存界面截图", str(default_p), "PNG (*.png)")
        if path and self.capture_window_png(path):
            self.append_log(f"已保存界面截图：{path}")

    def _export_drawing_json(self) -> None:
        default_p = RECORDS_DIR / f"drawing_{time.strftime('%Y%m%d_%H%M%S')}.json"
        path, _ = QFileDialog.getSaveFileName(self, "导出智能绘图 JSON", str(default_p), "JSON (*.json)")
        if not path:
            return
        payload = {
            "strokes": self.ctrl_draw.all_strokes(),
            "recognized": self.ctrl_draw.recognized.kind if self.ctrl_draw.recognized else None,
            "ideal_points": self.ctrl_draw.transformed_points,
        }
        Path(path).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        self.append_log(f"已导出绘图数据 JSON：{path}")

    def _show_help_dialog(self) -> None:
        QMessageBox.information(
            self,
            "操作指南与快捷键",
            "【五种工作模式数字键切换】\n"
            "  1 : 模式一 体感控制（无级调速 + S型加减速）\n"
            "  2 : 模式二 精密控制（姿态脉冲点动 + 蠕动微调 + 局部零点）\n"
            "  3 : 模式三 示教再现（SQLite存取 + 多倍速/正反向/循环 + 误差分析）\n"
            "  4 : 模式四 智能绘图（多图元识别规整 + 三次B样条平滑 + 自动绘制）\n"
            "  5 : 模式五 自动运行（7类参数化标准轨迹 + G00/G01/G02/G03 脚本）\n\n"
            "【常用全局快捷键】\n"
            "  Space : 开启/暂停当前模式的体感或绘图控制\n"
            "  Z     : 软件四元数姿态相对零点校准\n"
            "  H     : 工作台双轴回零\n"
            "  R / A : 模式四下『识别与规整』/『自动绘制下发』\n"
            "  ESC   : 全局紧急停止",
        )

    def closeEvent(self, event) -> None:  # noqa: N802
        self._timer.stop()
        self.stop_imu_driver()
        self.stage.disconnect()
        super().closeEvent(event)
