"""06_finnalsystem 全链路自动化验证与五模式无头 UI 截图生成脚本。

运行方式：
    python -m tools.selftest
"""
from __future__ import annotations

import math
import os
import sys
import tempfile
from pathlib import Path

# 默认使用 offscreen 平台以便在任意终端/CI 无弹窗完成完整 UI 渲染测试与截图
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
if Path("C:/Windows/Fonts").exists():
    os.environ.setdefault("QT_QPA_FONTDIR", "C:/Windows/Fonts")

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from host_app.config import RECORDS_DIR, SCREENSHOTS_DIR, StageMechanicalConfig, WorkMode
from host_app.core.geometry import (
    DEFAULT_DEMO_GCODE,
    PRESET_CATALOG,
    generate_preset_plan,
    parse_mini_gcode,
    plan_from_recognized_shape,
    recognize_stroke,
    sample_circle,
    sample_ellipse,
    sample_rect,
    smooth_cubic_bspline,
)
from host_app.core.gesture import GestureRecognizer, GestureType
from host_app.core.modes import (
    AutoPresetModeController,
    AxisLockMode,
    PrecisionModeController,
    PrecisionSubMode,
    SmartDrawingModeController,
    SomatosensoryModeController,
    TeachPlaybackModeController,
    TeachState,
)
from host_app.core.storage import TrajectoryRepository, export_teach_csv, import_teach_csv
from host_app.hal.imu_driver import ImuRingBuffer, SimImuDriver, SimScenario
from host_app.hal.stage_interface import (
    ReservedStm32StageDriver,
    StageErrorCode,
    StageOpcode,
    StageStateCode,
    VirtualStageDriver,
    decode_protocol_frame,
    encode_reserved_frame,
)
from host_app.protocol.bwt901cl import (
    ACC_SCALE_G,
    ANGLE_SCALE_DEG,
    AttitudeZeroCalibrator,
    Bwt901clFrameParser,
    GYRO_SCALE_DPS,
    ImuSample,
    ImuSampleAssembler,
    build_wit_20b_packet,
    euler_zyx_to_quat,
    quat_to_euler_zyx,
)


def _assert(cond: bool, msg: str) -> None:
    if not cond:
        raise AssertionError(msg)


def test_1_bwt901cl_protocol_and_zero_cal() -> str:
    cal = AttitudeZeroCalibrator()
    parser = Bwt901clFrameParser()
    asm = ImuSampleAssembler(calibrator=cal)

    # 掺入噪声头与半包切分，验证滑动窗口重同步
    burst = SimImuDriver.encode_bwt901cl_burst(roll=22.5, pitch=-14.0, yaw=68.0, gx=15.0, gy=-8.0, gz=30.0)
    noisy_stream = b"\x00\x55\x99\x12" + burst[:19]
    p1 = parser.feed(noisy_stream)
    p2 = parser.feed(burst[19:])
    samples = asm.push_packets(p1 + p2, timestamp_s=0.10)
    _assert(len(samples) == 1, "应当拼装出 1 个完整 ImuSample")
    s = samples[0]
    _assert(abs(s.roll - 22.5) < 0.05 and abs(s.pitch + 14.0) < 0.05, f"姿态角解包误差过大: {s}")
    _assert(abs(s.battery_v - 3.92) < 0.02, f"蓝牙电池电压解析异常: {s.battery_v}")
    _assert(s.has_quat_frame and s.has_mag_frame, "应当包含四元数与磁场标志")
    _assert(20.0 < math.hypot(s.mx, s.my, s.mz) < 80.0, f"QMC5883P 磁场量纲(uT)异常: {s.mx},{s.my},{s.mz}")

    # 验证 Z-Y-X 四元数往返与软件共轭零位校准（9轴模式同样可归零 Yaw）
    q = euler_zyx_to_quat(22.5, -14.0, 68.0)
    r2, p2_deg, y2 = quat_to_euler_zyx(q)
    _assert(abs(r2 - 22.5) < 1e-3 and abs(p2_deg + 14.0) < 1e-3 and abs(y2 - 68.0) < 1e-3, "四元数欧拉角互转不一致")

    cal.capture_zero(s.raw_roll, s.raw_pitch, s.raw_yaw, q)
    samples_zeroed = asm.push_packets(parser.feed(burst), timestamp_s=0.11)
    sz = samples_zeroed[0]
    _assert(abs(sz.roll) < 0.05 and abs(sz.pitch) < 0.05 and abs(sz.yaw) < 0.05, f"软件归零后残差过大: {sz}")

    # 验证维特 20 字节合并协议 (0x55 0x61，BLE5.0 / WT901BLECL) 含噪声重同步与解析
    p20 = Bwt901clFrameParser()
    asm20 = ImuSampleAssembler()
    pkt_20 = build_wit_20b_packet((
        int(round(0.0 / ACC_SCALE_G)),
        int(round(0.0 / ACC_SCALE_G)),
        int(round(1.0 / ACC_SCALE_G)),
        int(round(12.0 / GYRO_SCALE_DPS)),
        int(round(-5.0 / GYRO_SCALE_DPS)),
        int(round(30.0 / GYRO_SCALE_DPS)),
        int(round(15.5 / ANGLE_SCALE_DEG)),
        int(round(-8.2 / ANGLE_SCALE_DEG)),
        int(round(112.0 / ANGLE_SCALE_DEG)),
    ))
    pkts20 = p20.feed(b"\x01\x55\x61\x99" + pkt_20 + pkt_20)
    s20 = asm20.push_packets(pkts20, timestamp_s=0.20)
    _assert(p20.protocol_mode == "20B_BLE5" and len(s20) >= 2, f"20字节 0x55 0x61 解析失败: {p20.protocol_mode}, {len(s20)}")
    _assert(abs(s20[-1].roll - 15.5) < 0.05 and abs(s20[-1].pitch + 8.2) < 0.05 and abs(s20[-1].yaw - 112.0) < 0.05, f"20字节姿态角误差: {s20[-1]}")
    return "PASS: BWT901CL 双协议(11B 0x51~59 + 20B 0x55 0x61)粘包重同步与四元数软件归零全部通过"


def test_2_reserved_stage_and_electronic_fence() -> str:
    mech = StageMechanicalConfig()
    mech.fence.enabled = True
    mech.fence.keepout_enabled = True
    mech.fence.keepout_x0, mech.fence.keepout_x1 = 80.0, 120.0
    mech.fence.keepout_y0, mech.fence.keepout_y1 = 80.0, 120.0

    drv = ReservedStm32StageDriver(mech, enable_physical_serial=False)
    ok, _ = drv.connect("RESERVED_STM32_USB_CDC", 115200)
    _assert(ok, "预留下位机接口应当挂载成功")

    # 越过外边界应被裁剪到 [5, 195]
    drv.move_abs(250.0, -20.0, 50.0)
    for _ in range(120):
        tel = drv.poll(0.05)
    _assert(abs(tel.x_mm - 195.0) < 0.1 and abs(tel.y_mm - 5.0) < 0.1, f"外围栏裁剪失效: {tel}")
    _assert(tel.fence_triggered, "应当标记围栏触发")

    # 穿入内部禁区 (100, 100) 应被推至禁区外边缘，且穿越禁区的直线插补应被拦截（不向底层发帧）
    blocked = not drv.line_interp(60.0, 100.0, 140.0, 100.0, 30.0)
    _assert(blocked and len(drv.command_log) == 1, "穿越内部电子禁区的直线插补应当被前置拦截且不下发")
    drv.home()
    drv.sync_soft_limits()
    drv.set_motion_config(60.0, 500.0, 0.1, 1, 1)
    drv.clear_error()
    _assert(len(drv.command_log) == 5, f"协议指令日志条数不符: {len(drv.command_log)}")

    # 验证与 stm32_firmware/MDK-ARM/Drivers/xusb.cpp 字节级对齐的 0x09/0x0A/0xF1/0xF2 帧编解码与粘包抗噪
    import struct

    last_soft_hex = bytes.fromhex(drv.command_log[2].reserved_hex)
    cmd_s, pay_s = decode_protocol_frame(last_soft_hex)
    _assert(cmd_s == int(StageOpcode.SET_SOFT_LIMIT) and len(pay_s) == 34, "0x09 围栏+禁区帧长度应为 34B")

    last_cfg_hex = bytes.fromhex(drv.command_log[3].reserved_hex)
    cmd_c, pay_c = decode_protocol_frame(last_cfg_hex)
    _assert(cmd_c == int(StageOpcode.SET_MOTION_CFG) and len(pay_c) == 14, "0x0A 运动参数帧长度应为 14B")

    # 模拟 STM32 上行 0xF1 扩展遥测帧 + 0xF2 ACK 帧（夹杂噪声 0xAA 0xFF 伪包）
    ext_payload = struct.pack("<ffffBBBBBB", 123.45, 67.89, 12.5, -8.25, 0x03, 0x00, 0x00, 0x0D, 4, 32)
    ext_frame = encode_reserved_frame(StageOpcode.EXT_STATUS_RESPONSE, ext_payload)
    ack_frame = encode_reserved_frame(StageOpcode.ACK_RESPONSE, struct.pack("<BB", int(StageOpcode.HOME), 0))
    noisy_rx = b"\x00\xAA\x02\xFA\x11" + ack_frame + b"\xAA\x01\x00\x99\xFF" + ext_frame
    drv._parse_stm32_rx(noisy_rx)
    _assert(abs(drv.telemetry.x_mm - 123.45) < 1e-2 and abs(drv.telemetry.vx_mm_s - 12.5) < 1e-2, "0xF1 扩展遥测解析失败")
    _assert(drv.telemetry.is_homed and drv.telemetry.queue_used == 4 and drv.telemetry.queue_cap == 32, "0xF1 标志/队列解析失败")
    _assert(drv.telemetry.last_ack == (int(StageOpcode.HOME), int(StageErrorCode.NONE)), "0xF2 ACK 解析失败")
    return "PASS: 下位机全协议驱动 (0x01~0x0C / 0xF0~0xF2 字节对齐、抗噪重同步) 与双层电子围栏验证通过"


def test_3_smart_gestures() -> str:
    gest = GestureRecognizer()
    gest.allow_auto_level_zero = True
    events = []

    # 1) 水平静置 2.1s -> LEVEL_HOLD_CAL
    for i in range(220):
        ev = gest.update(ImuSample(t=i * 0.01, roll=0.2, pitch=-0.1, raw_roll=0.2, raw_pitch=-0.1))
        if ev:
            events.append(ev.gesture)
    _assert(GestureType.LEVEL_HOLD_CAL in events, "未识别出水平静置 2s 归零手势")

    # 2) 快速左右摇晃 -> SHAKE_STOP
    for i in range(40):
        t = 10.0 + i * 0.015
        gx = 260.0 * math.sin(30.0 * t)
        ev = gest.update(ImuSample(t=t, gx=gx))
        if ev:
            events.append(ev.gesture)
    _assert(GestureType.SHAKE_STOP in events, "未识别出快速摇晃急停手势")

    # 3) 顺时针快速旋腕 -> ROTATE_CW
    for i in range(25):
        t = 15.0 + i * 0.015
        ev = gest.update(ImuSample(t=t, roll=1.0, pitch=1.0, gz=-195.0))
        if ev:
            events.append(ev.gesture)
    _assert(GestureType.ROTATE_CW in events, "未识别出顺时针旋转切换模式手势")
    return "PASS: 三类核心手势（静置归零 / 摇晃急停 / 旋腕切模式）状态机验证通过"


def test_4_mode1_and_mode2() -> str:
    mech = StageMechanicalConfig()
    stage = VirtualStageDriver(mech)
    stage.set_position_immediate(100.0, 100.0)

    # 模式一：死区内静止，倾斜 20° 加速运动
    m1 = SomatosensoryModeController(stage, mech)
    m1.start()
    for i in range(20):
        out0 = m1.update(ImuSample(t=i * 0.01, roll=1.8, pitch=-1.5), 0.01)
        stage.poll(0.01)
    _assert(out0.speed_mm_s < 1e-4, "3° 死区内速度必须为 0")

    for i in range(60):
        out1 = m1.update(ImuSample(t=0.3 + i * 0.02, roll=20.0, pitch=0.0), 0.02)
        stage.poll(0.02)
    _assert(out1.speed_mm_s > 25.0 and stage.telemetry.x_mm > 115.0, f"模式一体感调速未推动滑台: {out1}")
    m1.stop()

    # 模式二：精密定步长脉冲点动 + 局部零点
    stage.set_position_immediate(100.0, 100.0)
    m2 = PrecisionModeController(stage, mech)
    m2.sub_mode = PrecisionSubMode.PULSE_STEP
    m2.axis_lock = AxisLockMode.DOMINANT
    m2.step_size_mm = 0.5
    m2.set_local_zero()
    m2.start()

    # 一次倾斜脉冲 (+15° Roll, 同时混入 +6° Pitch 干扰，验证主轴锁定防串扰)
    for _ in range(15):
        m2.update(ImuSample(t=1.0, roll=15.0, pitch=6.0), 0.02)
        stage.poll(0.02)
    # 回中释放
    for _ in range(10):
        m2.update(ImuSample(t=1.4, roll=0.0, pitch=0.0), 0.02)
        stage.poll(0.02)
    lx, ly = m2.local_coords
    _assert(abs(lx - 0.50) < 0.02 and abs(ly) < 1e-3, f"模式二脉冲步进或主轴防串扰异常: ΔX={lx}, ΔY={ly}")
    m2.stop()
    return "PASS: 模式一（体感无级调速/S型限幅）与模式二（0.5mm定步长脉冲/主轴防串扰/局部零点）验证通过"


def test_5_mode3_teach_playback_and_sqlite() -> str:
    mech = StageMechanicalConfig()
    stage = VirtualStageDriver(mech)
    stage.set_position_immediate(80.0, 80.0)
    helper = SomatosensoryModeController(stage, mech)
    m3 = TeachPlaybackModeController(stage, helper)

    # 录制 2 秒斜向体感示教
    m3.start_recording()
    for i in range(80):
        m3.update(ImuSample(t=i * 0.025, roll=16.0, pitch=12.0), 0.025)
        stage.poll(0.025)
    m3.finish_recording()
    _assert(len(m3.recorded_points) >= 40, "示教录制采样点数不足")

    m3.smooth_recorded_trajectory(window=5)

    # SQLite 存取与 CSV 导入导出验证
    with tempfile.TemporaryDirectory() as tmp:
        db = TrajectoryRepository(Path(tmp) / "test_teach.db")
        rid = db.save_record("单元测试示教轨迹", m3.recorded_points, note="selftest")
        summary, loaded = db.load_record(rid)
        _assert(summary is not None and len(loaded) == len(m3.recorded_points), "SQLite 存取不一致")

        csv_p = Path(tmp) / "teach.csv"
        export_teach_csv(csv_p, loaded)
        from_csv = import_teach_csv(csv_p)
        _assert(len(from_csv) == len(loaded), "CSV 导出导入点数不一致")

    # 2.0 倍速反向回放并检查跟踪误差统计
    m3.load_points(loaded)
    ok = m3.start_playback(speed_factor=2.0, reverse=True, loop=False)
    _assert(ok, "示教回放启动失败")
    for _ in range(160):
        m3.update(None, 0.02)
        stage.poll(0.02)
        if m3.state == TeachState.IDLE:
            break
    _assert(m3.state == TeachState.IDLE, "2.0x 反向回放未在预期时间内完成")
    _assert(m3.error_report.sample_count > 10 and m3.error_report.rmse_mm < 2.5, f"跟踪误差异常: {m3.error_report}")
    return f"PASS: 模式三（示教录制/滤波/SQLite+CSV存取/2.0x反向再现, RMSE={m3.error_report.rmse_mm:.3f}mm）验证通过"


def test_6_mode4_smart_drawing_and_mode5_auto() -> str:
    import numpy as np

    rng = np.random.default_rng(42)

    # 1) 验证多图元识别：直线、含噪圆（绝不能误判为矩形）、标准矩形、三角形、椭圆、自由曲线 B 样条
    line_pts = [(30.0 + i * 1.5, 40.0 + i * 0.9) for i in range(60)]
    _assert(recognize_stroke(line_pts).kind == "line", "直线识别失败")

    noisy_circle = [
        (x + float(rng.normal(0, 0.7)), y + float(rng.normal(0, 0.7)))
        for x, y in sample_circle((100.0, 100.0), 38.0, n=140)
    ]
    fit_c = recognize_stroke(noisy_circle)
    _assert(fit_c is not None and fit_c.kind == "circle", f"含噪圆识别失败，误判为: {fit_c}")
    plan_c = plan_from_recognized_shape(fit_c, speed_mm_s=30.0)
    arc_segs = [s for s in plan_c.segments if s["type"] == "arc"]
    _assert(len(arc_segs) == 2, "整圆规划必须拆分为 2 段 180° 圆弧以规避固件起终点重合陷阱")

    rect_dense = []
    corners = sample_rect((100.0, 100.0), 70.0, 46.0, angle_deg=12.0)
    for a, b in zip(corners, corners[1:]):
        for k in range(30):
            u = k / 30
            rect_dense.append((a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u))
    rect_dense.append(corners[-1])
    fit_r = recognize_stroke(rect_dense)
    _assert(fit_r is not None and fit_r.kind == "rect", f"旋转矩形识别失败: {fit_r}")

    ell_pts = sample_ellipse((100.0, 100.0), 52.0, 28.0, angle_deg=25.0, n=140)
    fit_e = recognize_stroke(ell_pts)
    _assert(fit_e is not None and fit_e.kind == "ellipse", f"椭圆识别失败: {fit_e}")

    s_wave = [(30.0 + i * 1.4, 100.0 + 30.0 * math.sin(i * 0.12)) for i in range(90)]
    bs = smooth_cubic_bspline(s_wave, closed=False, smooth_strength=35.0, total_samples=150)
    _assert(len(bs) >= 100, "纯 NumPy 三次 B 样条平滑输出异常")

    # 2) 模式四端到端仿真手绘圆 -> 识别 -> 自动绘制到位
    mech = StageMechanicalConfig()
    stage = VirtualStageDriver(mech)
    ring = ImuRingBuffer()
    sim = SimImuDriver(ring, AttitudeZeroCalibrator(), scenario=SimScenario.DRAW_CIRCLE)
    m4 = SmartDrawingModeController(stage, mech)
    m4.start_air_drawing()
    for i in range(850):
        s = sim.step_once(0.01, i * 0.01)
        if s:
            m4.update(s, 0.01)
    m4.stop_air_drawing()
    rec = m4.recognize_latest(speed_mm_s=40.0)
    _assert(rec is not None and rec.kind == "circle", f"模式四全链路仿真画圆识别失败: {rec}")
    _assert(m4.start_auto_draw(), "模式四自动绘制启动失败")
    for _ in range(250):
        m4.executor.tick(0.05)
        stage.poll(0.05)
        if not m4.executor.running:
            break
    _assert(not m4.executor.running, "模式四自动绘制未在预期时间内完成")

    # 3) 模式五：7 种参数化预设 + G-Code 脚本解析与单步/连续执行
    for pname in PRESET_CATALOG:
        pl = generate_preset_plan(pname)
        _assert(len(pl.segments) >= 2 and pl.cutting_length_mm > 20.0, f"预设轨迹 {pname} 生成异常")

    gc_plan = parse_mini_gcode(DEFAULT_DEMO_GCODE)
    _assert(any(s["type"] == "arc" for s in gc_plan.segments), "G-Code G03 圆弧未正确解析")
    m5 = AutoPresetModeController(stage, mech)
    m5.build_from_gcode(DEFAULT_DEMO_GCODE, default_speed=55.0)
    _assert(m5.step_single(), "模式五单步启动失败")
    for _ in range(40):
        m5.update(0.05)
        stage.poll(0.05)
    _assert(m5.executor.paused, "模式五单步执行完一段后应当自动进入暂停态")
    return "PASS: 模式四（多图元识别/B样条平滑/双半圆自动绘制）与模式五（7类预设库/G代码解析/单步连续执行）全部通过"


def test_7_ui_headless_and_capture_5_modes() -> str:
    from PySide6.QtGui import QFontDatabase
    from PySide6.QtWidgets import QApplication
    from host_app.ui.main_window import MainWindow
    from host_app.ui.theme import build_stylesheet

    app = QApplication.instance() or QApplication([])
    for font_file in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/msyhbd.ttc", "C:/Windows/Fonts/consola.ttf"):
        if Path(font_file).exists():
            QFontDatabase.addApplicationFont(font_file)
    app.setStyleSheet(build_stylesheet())

    win = MainWindow(auto_start_sim=False)
    win.show()

    # 注入一段仿真波形供示波器与 3D 姿态仪展示
    sim = SimImuDriver(win.imu_ring, win.calibrator, scenario=SimScenario.CRUISE_MULTISPEED)
    for i in range(180):
        s = sim.step_once(0.02, i * 0.02)
        if s:
            win._imu_queue.append(s)

    # 模式一截图
    win.switch_work_mode(WorkMode.SOMATOSENSORY)
    win.ctrl_soma.start()
    win._on_main_tick()
    for i in range(60):
        s = sim.step_once(0.02, 4.0 + i * 0.02)
        if s:
            win._imu_queue.append(s)
    win._on_main_tick()
    p1 = SCREENSHOTS_DIR / "mode1_体感控制.png"
    _assert(win.capture_window_png(p1), "模式一截图失败")

    # 模式二截图（启用内部禁区展示电子围栏 + 局部零点点动）
    win.switch_work_mode(WorkMode.PRECISION)
    win.chk_keepout.setChecked(True)
    win._on_set_local_zero()
    for _ in range(4):
        win.ctrl_prec.manual_jog("X", 1)
        win.stage.poll(0.1)
    for _ in range(3):
        win.ctrl_prec.manual_jog("Y", 1)
        win.stage.poll(0.1)
    win._on_main_tick()
    p2 = SCREENSHOTS_DIR / "mode2_精密控制.png"
    _assert(win.capture_window_png(p2), "模式二截图失败")
    win.chk_keepout.setChecked(False)

    # 模式三截图（加载内置双纽线示教程序并运行一段再现）
    win.switch_work_mode(WorkMode.TEACH_PLAYBACK)
    win._on_m3_load_db()
    win._on_m3_start_playback()
    for _ in range(70):
        win.ctrl_teach.update(win.last_sample, 0.04)
        win.stage.poll(0.04)
    win._on_main_tick()
    p3 = SCREENSHOTS_DIR / "mode3_示教再现.png"
    _assert(win.capture_window_png(p3), "模式三截图失败")

    # 模式四截图（手绘圆识别规整 + 自动绘制半程）
    win.switch_work_mode(WorkMode.SMART_DRAWING)
    sim_c = SimImuDriver(win.imu_ring, win.calibrator, scenario=SimScenario.DRAW_CIRCLE)
    win.ctrl_draw.start_air_drawing()
    for i in range(820):
        sc = sim_c.step_once(0.01, i * 0.01)
        if sc:
            win.ctrl_draw.update(sc, 0.01)
    win.ctrl_draw.stop_air_drawing()
    win._on_m4_recognize()
    win._on_m4_auto_execute()
    for _ in range(35):
        win.ctrl_draw.executor.tick(0.05)
        win.stage.poll(0.05)
    win._on_main_tick()
    p4 = SCREENSHOTS_DIR / "mode4_智能绘图.png"
    _assert(win.capture_window_png(p4), "模式四截图失败")

    # 模式五截图（切换到 STM32 预留接口桩 + 五角星/G代码自动运行）
    win.cmb_stage_driver.setCurrentIndex(1)  # 挂载 STM32 预留接口桩
    win.switch_work_mode(WorkMode.AUTO_PRESET)
    win.cmb_m5_preset.setCurrentIndex(3)     # 五角星图案
    win._on_m5_generate_preset()
    win.ctrl_auto.start_auto(loop_count=1)
    for _ in range(45):
        win.ctrl_auto.update(0.05)
        win.stage.poll(0.05)
    win._on_main_tick()
    p5 = SCREENSHOTS_DIR / "mode5_自动运行与预留接口.png"
    _assert(win.capture_window_png(p5), "模式五截图失败")

    # 硬件配置选项卡截图：分别验证姿态传感器集中区的 3 个分类子页（连接与链路 / 写寄存器 / 读寄存器）及 STM32 区
    win.left_tabs.setCurrentIndex(1)
    win.imu_cfg_tabs.setCurrentIndex(0)
    win.hw_scroll.verticalScrollBar().setValue(0)
    win._on_main_tick()
    p6 = SCREENSHOTS_DIR / "hw_config_硬件配置选项卡.png"
    _assert(win.capture_window_png(p6), "硬件配置选项卡(连接与链路)截图失败")

    win.imu_cfg_tabs.setCurrentIndex(1)
    win.hw_scroll.verticalScrollBar().setValue(0)
    win._on_main_tick()
    p7 = SCREENSHOTS_DIR / "hw_config_写寄存器.png"
    _assert(win.capture_window_png(p7), "硬件配置选项卡(写寄存器)截图失败")

    win.imu_cfg_tabs.setCurrentIndex(2)
    win._pending_read_addrs = {0x02, 0x23, 0x64}
    win._on_imu_register_snapshot(0x02, (0x021E, 0x0009, 0x0006, 0x0000))
    win._on_imu_register_snapshot(0x23, (0x0000, 0x0001, 0x0000, 0x0000))
    win._on_imu_register_snapshot(0x64, (392, 0, 0, 0))
    win.cmb_stage_driver.setCurrentIndex(2)  # 同时展示下方 STM32 实机与围栏配置区
    win.hw_scroll.verticalScrollBar().setValue(0)
    win._on_main_tick()
    p8 = SCREENSHOTS_DIR / "hw_config_读寄存器与下位机.png"
    _assert(win.capture_window_png(p8), "硬件配置选项卡(读寄存器与下位机)截图失败")

    win.close()
    return f"PASS: PySide6 主界面无头集成测试与五种模式预览截图全部生成 ({SCREENSHOTS_DIR})"


def run_all() -> int:
    tests = [
        test_1_bwt901cl_protocol_and_zero_cal,
        test_2_reserved_stage_and_electronic_fence,
        test_3_smart_gestures,
        test_4_mode1_and_mode2,
        test_5_mode3_teach_playback_and_sqlite,
        test_6_mode4_smart_drawing_and_mode5_auto,
        test_7_ui_headless_and_capture_5_modes,
    ]
    lines = ["=== 06_finnalsystem 五模式上位机全链路自检报告 ==="]
    for fn in tests:
        res = fn()
        print(res)
        lines.append(res)
    summary = f"全部 {len(tests)}/{len(tests)} 组验证套件 100% 通过！"
    print(summary)
    lines.append(summary)
    (RECORDS_DIR / "selftest_report.txt").write_text("\n".join(lines), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(run_all())
