"""Read-only IMU acquisition with optional drawing through the shared J18 connection."""

import csv
import time
from collections import deque
from dataclasses import replace
from enum import Enum
from itertools import pairwise
from pathlib import Path

import numpy as np
from PySide6.QtCore import QThread, QTimer, QUrl, Signal, Slot
from PySide6.QtGui import QDesktopServices, QKeySequence, QShortcut
from PySide6.QtWidgets import QFileDialog, QMainWindow
from serial.tools import list_ports

from basic_xy_host.serial_comm import is_stage_usb

from . import bench_ui, xy_data
from .motion_io import ImuReader
from .shape_review import ShapeReview
from .shapes import ManualStrokeTracker, drawing_error
from .ui import icon
from .xy import MAX_GAP, RELATIVE_HZ, Plane, Settings, calibrate, compare

TRACKING_LABELS = {
    "locked": "已停稳",
    "idle": "等待起步",
    "braking": "减速判别",
    "inertial": "运动",
    "coasting": "匀速保持",
    "continuous": "连续运动",
}


class ImuState(Enum):
    OFFLINE = "离线"
    DISCONNECTING = "断开中"
    WAITING = "等待数据"
    CALIBRATING = "静止采样"
    TRACKING = "接收中"
    INTERRUPTED = "断流"


class StrokeState(Enum):
    WAITING = "等待就绪"
    READY = "待绘制"
    DRAWING = "绘制中"
    REVIEWABLE = "待复核"
    REVIEWING = "分段复核"


class Comparison(QThread):
    ready = Signal(int, object)
    failed = Signal(int, str)

    def __init__(self, version, rows, base, cfg):
        super().__init__()
        self.version = version
        self.args = (rows, base, replace(cfg))

    def run(self):
        try:
            trace = compare(*self.args)
        except (
            ArithmeticError,
            IndexError,
            RuntimeError,
            TypeError,
            ValueError,
        ) as exc:
            self.failed.emit(self.version, str(exc) or type(exc).__name__)
        else:
            self.ready.emit(self.version, trace)


class Window(QMainWindow):
    def __init__(self, output, session):
        super().__init__()
        self.output = Path(output)
        self.session = session
        self.live_settings = self.cfg = Settings()
        self.reader = self.recorder = self.replay = self.worker = None
        self.replay_clock = None
        self.base = self.engine = self.cal_rows = self.comparison = None
        self.pending = None
        self.mode = ""
        self.axis_mode = None
        self.source = ""
        self.last = self.arrival = None
        self.count = self.gaps = self.errors = self.version = 0
        self.closing = self.lost = self.disconnecting = False
        self.history = deque(maxlen=18000)
        self.shapes = ManualStrokeTracker()
        self.live_round = False
        self.round_id = 0
        self._reviewing = False
        self.interactive_demo = False
        self.demo_start = None
        self.reviewed = None
        self.preview_points = None
        self.preview_count = 0
        self.recent = xy_data.Recent()
        self.autosave_error = ""
        self.record_error = ""
        self.origin = 0.0
        self.canvas_origin = None
        self.rate_window = deque(maxlen=130)
        self.redraw = True
        self.recompute = QTimer(self)
        self.recompute.setSingleShot(True)
        self.recompute.timeout.connect(self.compare_async)
        bench_ui.build(self)
        self._show_round(True)
        self.ports()
        for combo in (self.channel, self.span, self.scale):
            combo.currentIndexChanged.connect(self.dirty)
        self.tabs.currentChanged.connect(self.dirty)
        self.shape_key = QShortcut(QKeySequence("Space"), self)
        self.shape_key.setAutoRepeat(False)
        self.shape_key.activated.connect(self.mark_shape)
        for key, fn in [
            ("Ctrl+O", self.load_csv),
            ("Ctrl+R", self.toggle_record),
            ("Z", self.zero_position),
            ("S", self.confirm_stop),
        ]:
            sc = QShortcut(QKeySequence(key), self)
            sc.setAutoRepeat(False)
            sc.activated.connect(fn)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)
        self.update_ui()

    @property
    def imu_state(self):
        # Derive state from the reader and estimator so a callback cannot leave a stale ready flag.
        if self.disconnecting:
            return ImuState.DISCONNECTING
        if not self.mode:
            return ImuState.OFFLINE
        if self.lost:
            return ImuState.INTERRUPTED
        if self.engine is not None:
            return ImuState.TRACKING
        return ImuState.CALIBRATING if self.pending else ImuState.WAITING

    @property
    def stroke_state(self):
        if self.shapes.drawing:
            return StrokeState.DRAWING
        if self._can_review():
            return StrokeState.REVIEWING if self._reviewing else StrokeState.REVIEWABLE
        return StrokeState.READY if self.imu_state == ImuState.TRACKING else StrokeState.WAITING

    def show_tools(self, index):
        self.tabs.setCurrentIndex(index)
        self.imu_tools.show()
        self.imu_tools.raise_()
        self.imu_tools.activateWindow()
        self.redraw = True
        self.update_ui()

    def dirty(self):
        self.redraw = True

    def resizeEvent(self, event):
        super().resizeEvent(event)
        height = event.size().height()
        compact = height < 710
        for panel in getattr(self, "panels", ()):
            panel.setSpacing(2 if compact else 7)
            panel.setContentsMargins(19, 8 if compact else 12, 19, 8 if compact else 12)
        if hasattr(self, "kin_grid"):
            self.kin_grid.setVerticalSpacing(
                1 if compact else 7 if height >= 760 else 4
            )
            if height >= 760:
                self.panels[0].setSpacing(11)

    def notify(self, text, error=False):
        self.note.setText(text)
        self.note.setToolTip(text)
        self.note.setStyleSheet("color:#ae451c" if error else "color:#405774")

    def ports(self):
        try:
            ports = sorted(list_ports.comports(), key=lambda p: p.device)
        except OSError as exc:
            self.notify(str(exc), True)
            return
        self.session.populate(ports)
        if self.mode:
            return
        old = self.port.currentData()
        self.port.clear()
        self.port.addItem("IMU 串口", None)
        likely = []
        for p in ports:
            if is_stage_usb(p) or p.device.casefold() == self.session.port.casefold():
                continue
            desc = p.description or ""
            self.port.addItem(f"{p.device} · {desc}", p.device)
            if any(k in desc.upper() for k in ("CH340", "BWT901", "WITMOTION")):
                likely.append(p.device)
        if old and self.port.findData(old) > 0:
            self.port.setCurrentIndex(self.port.findData(old))
        elif len(likely) == 1:
            self.port.setCurrentIndex(self.port.findData(likely[0]))
        self.notify(
            "115200 bps   ·   连接后查询 IMU 模式，不改变配置"
            if self.port.currentData()
            else "未选定 IMU 串口"
        )

    def reset_source(self, mode, source):
        self.save_recent()
        # Each playback can restore and tune its own parameters. A file must
        # never turn off stop detection or change the live filter on reconnect.
        cfg = replace(self.live_settings, trim_x=0.0, trim_y=0.0)
        if mode == "serial":
            self.live_settings = cfg
        self.restore_settings(cfg)
        self.mode, self.source = mode, source
        self.axis_mode = None
        self.interactive_demo = False
        self.demo_start = None
        self.drawing.set_source(mode, source)
        self.lost = False
        self.count = self.gaps = self.errors = 0
        self.last = self.arrival = None
        self.base = self.engine = self.cal_rows = self.comparison = None
        self.rate_window.clear()
        self.cal_source.setText(self.short_source())
        self.cal_source.setToolTip(source)
        self.begin_calibration()

    def short_source(self):
        return (
            "CSV 回放"
            if self.mode == "csv"
            else "模拟输入"
            if self.mode == "demo"
            else self.source
        )

    def connection(self):
        if self.closing or self.disconnecting:
            return
        if self.reader:
            self.disconnecting = True
            self.reader.cancel.set()
            self.update_ui()
            return
        if self.replay is not None:
            self.finish_source("回放已停止")
            return
        if not self.port.currentData():
            self.ports()
        port = self.port.currentData()
        if not port:
            self.notify("没有可用的 IMU 串口", True)
            return
        if port.casefold() == self.session.port.casefold():
            self.notify("IMU 与下位机必须使用不同串口，请重新选择", True)
            return
        self.reset_source("serial", port)
        self.reader = ImuReader(port)
        self.reader.batch.connect(self.feed)
        self.reader.telemetry.connect(self.diagnostics)
        self.reader.mode_changed.connect(self.imu_mode_changed)
        self.reader.notice.connect(self.issue)
        self.reader.finished.connect(self.disconnected)
        self.opened = time.perf_counter()
        self.read_imu_mode()
        self.reader.start()
        self.notify(f"{port} · 等待六轴数据")
        self.update_ui()

    def read_imu_mode(self):
        if self.reader and self.mode == "serial" and not self.disconnecting and not self.closing:
            self.axis_mode = "读取中"
            self.reader.request_mode()
            self.update_mode_label()

    @Slot(str)
    def imu_mode_changed(self, mode):
        if (self.reader is not None and self.sender() is self.reader
                and self.mode == "serial" and not self.disconnecting and not self.lost):
            self.axis_mode = mode
            self.update_mode_label()

    def update_mode_label(self):
        connected = bool(self.reader and not self.disconnecting and not self.lost and not self.closing)
        title = f"模式 {self.axis_mode or '未知'}" if connected else "模式 —"
        if self.imu_mode.text() != title:
            self.imu_mode.setText(title)
            self.imu_mode.setAccessibleName(f"IMU {title}，点击重新查询")
        self.imu_mode.setEnabled(connected and self.axis_mode != "读取中")

    @property
    def recorded_mode(self):
        return self.axis_mode if self.axis_mode in ("六轴", "九轴") else None

    @Slot(object)
    def diagnostics(self, item):
        self.errors = item[4].get("checksum_errors", 0)

    def issue(self, message):
        if self.disconnecting:
            return
        self.interrupt(message)

    def reset_strokes(self):
        self.reviewed = None
        self.shapes.reset()
        self.round_path.set_data([])
        self._show_round(True)

    def _clear_track(self):
        """A new odometry frame invalidates the plot origin and unfinished strokes."""
        self.history.clear()
        self.canvas_origin = None
        self.reset_strokes()
        self.freeze.setChecked(False)
        self.freeze_view()

    def interrupt(self, reason):
        if self.lost:
            return
        self.stop_record()
        self.save_recent()
        self.lost = True
        self.axis_mode = None
        self.gaps += 1
        self.engine = self.last = None
        self.reset_strokes()
        self.freeze.setChecked(False)
        self.freeze_view()
        self.rate_window.clear()
        self.pending = []
        self.cal_state.setText("信号中断 · 等待重新校准")
        self.notify(reason, True)

    def disconnected(self):
        self.reader.deleteLater()
        self.reader = None
        self.disconnecting = False
        self.finish_source("IMU 已断开" if not self.lost else self.note.text())

    def finish_source(self, reason):
        if self.mode == "serial" and self.shapes.drawing:
            self.reset_strokes()
        elif self.shapes.drawing:
            reason += " · 点击停止绘制预览本轮"
        self.drawing.set_source("", "")
        self.interactive_demo = False
        self.demo_start = None
        self.save_recent()
        self.replay = self.replay_clock = None
        self.mode = ""
        self.axis_mode = None
        self.stop_record()
        if self.pending is not None:
            self.cal_state.setText("静止采样未完成")
            self.pending = None
        self.notify(reason, self.lost)
        self.update_ui()
        if self.closing:
            QTimer.singleShot(0, self.close)

    def start_demo(self):
        if not self.mode:
            self.start_replay(xy_data.demo(circle=True), "demo", "模拟输入")
            self.interactive_demo = True
            self.update_ui()

    def load_csv(self):
        if self.mode:
            return
        f, _ = QFileDialog.getOpenFileName(
            self, "回放六轴 CSV", str(self.output.parent), "六轴记录 (*.csv)"
        )
        if f:
            try:
                rows = xy_data.read_rows(f)
                saved = xy_data.saved_capture(f)
                if isinstance(saved, Settings):
                    base = calibrate(rows)
                    self.reset_source("csv", f)
                    self.count = len(rows)
                    self.pending = rows
                    self.restore_settings(saved)
                    self.set_baseline(base)
                    self.settings_changed()
                    self.show_tools(1)
                    self.finish_source(f"已载入静止记录 · {len(rows):,} 组")
                else:
                    self.start_replay(rows, "csv", f, saved)
            except (OSError, ValueError, csv.Error) as exc:
                self.notify(str(exc), True)

    def restore_settings(self, cfg):
        self.cfg = cfg
        for k, box in self.edits.items():
            box.blockSignals(True)
            box.setValue(getattr(cfg, k))
            box.blockSignals(False)
        for box, value in ((self.zupt, cfg.zupt), (self.tilt_assist, cfg.tilt_assist)):
            box.blockSignals(True)
            box.setChecked(value)
            box.blockSignals(False)

    def start_replay(self, rows, mode, source, engine=None):
        self.reset_source(mode, source)
        if mode == "csv" and engine is None:
            # Older single-stroke captures contain only a half-second stationary lead-in.
            self.target = 0.45
        elif mode == "demo":
            self.target = 3
        if engine:
            self.engine, self.base = engine, engine.base
            self.pending = None
            self.restore_settings(engine.settings)
            self.progress.setValue(100)
            self.cal_state.setText("已恢复记录起点的积分状态")
        self.imu_tools.hide()
        self.replay = rows
        self.replay_clock = rows[:, 0]
        if mode == "csv":
            # Fast-forward long silences only on the playback clock. Keep the
            # sensor timestamps intact so feed() still detects every real gap.
            intervals = np.diff(self.replay_clock)
            if np.any(intervals > 1.0):
                self.replay_clock = np.r_[0.0, np.cumsum(np.minimum(intervals, 1.0))]
        self.index = 0
        self.opened = time.perf_counter()
        self.notify(f"{self.short_source()} · {len(rows):,} 组")
        self.update_ui()

    def begin_calibration(self):
        self.demo_start = None
        self.save_recent()
        self.cal_source.setText(self.short_source())
        self.pending = []
        self.engine = None
        self.version += 1
        self.recompute.stop()
        self.base = self.cal_rows = self.comparison = None
        self._clear_track()
        self.noise.set_data([])
        self.drift.set_data([])
        for item in self.summary.values():
            item.setText("—")
        self.target = self.duration.currentData()
        self.duration.setEnabled(False)
        self.progress.setValue(0)
        self.cal_state.setText("等待静止数据")
        self.notify(f"手持静止采样 · {self.target} 秒")

    def request_calibration(self):
        if self.recorder or self.disconnecting:
            return
        if not self.mode:
            self.connection()
        else:
            self.begin_calibration()
        self.update_ui()

    def accept_baseline(self):
        try:
            base = calibrate(self.pending)
        except ValueError as exc:
            self.pending = []
            self.progress.setValue(0)
            self.notify(f"{exc} · 重新采样中", True)
            self.cal_state.setText(str(exc))
            self.noise.set_data([])
            return
        self.set_baseline(base)
        self.use_noise()
        self.notify("静止校准完成 · 已建立姿态基准，里程计从零开始")

    def set_baseline(self, base):
        self.base = base
        self.cal_rows, self.pending = self.pending, None
        self.engine = Plane(base, self.cfg)
        self.engine.last = self.cal_rows[-1][0]
        self._clear_track()
        self.progress.setValue(100)
        self.cal_state.setText(
            f"基准已建立   ·   {base.count} 组   ·   {base.duration:.2f} s"
        )
        self.cal_source.setText(self.short_source())
        self.summary["平面噪声 σ  ·  X / Y"].setText(
            " / ".join(f"{n:.2f}" for n in base.noise) + " mg"
        )
        self.summary["陀螺零偏  ·  X / Y / Z"].setText(
            " / ".join(f"{n:+.3f}" for n in base.gyro_bias) + " °/s"
        )

    def use_noise(self):
        if not self.base or self.recorder:
            return
        for key, value in (
            ("deadband", self.base.threshold),
            ("gyro_limit", self.base.angular_threshold),
        ):
            self.edits[key].blockSignals(True)
            self.edits[key].setValue(value)
            self.edits[key].blockSignals(False)
        self.settings_changed()

    def settings_changed(self):
        if self.recorder:
            return
        self.save_recent()
        for key, box in self.edits.items():
            setattr(self.cfg, key, box.value())
        self.cfg.zupt = self.zupt.isChecked()
        self.cfg.tilt_assist = self.tilt_assist.isChecked()
        if not self.mode and self.sender() is self.tilt_assist:
            self.live_settings.tilt_assist = self.cfg.tilt_assist
        if self.cal_rows is not None:
            self.comparison = None
            self.drift.set_data([])
            self.version += 1
            self.recompute.start(140)
            self.summary["漂移峰值  ·  未抑制 / 当前"].setText("计算中")
            self.save.setEnabled(False)

    def compare_async(self):
        if self.worker or self.closing or self.cal_rows is None:
            return
        self.worker = Comparison(self.version, self.cal_rows, self.base, self.cfg)
        self.worker.ready.connect(self.show_comparison)
        self.worker.failed.connect(self.comparison_failed)
        self.worker.finished.connect(self.compared)
        self.worker.start()

    def comparison_failed(self, version, reason):
        if version == self.version and not self.closing:
            self.summary["漂移峰值  ·  未抑制 / 当前"].setText("计算失败")
            self.notify(f"静止误差计算失败 · {reason}", True)

    def compared(self):
        version = self.worker.version
        self.worker.deleteLater()
        self.worker = None
        if self.closing:
            QTimer.singleShot(0, self.close)
        elif version != self.version and self.cal_rows is not None:
            self.recompute.start(5)

    def show_comparison(self, version, trace):
        if version != self.version:
            return
        self.comparison = trace
        self.noise.set_data(trace[:, :3], self.cfg.deadband)
        before = np.linalg.norm(trace[:, 3:5], axis=1)
        after = np.linalg.norm(trace[:, 5:7], axis=1)
        self.drift.set_data(np.column_stack((trace[:, 0], before, after)))
        self.summary["漂移峰值  ·  未抑制 / 当前"].setText(
            f"{max(before):.2f} / {max(after):.2f} mm"
        )
        self.update_ui()

    def save_calibration(self):
        if self.comparison is None:
            return
        try:
            path = xy_data.save_baseline(
                self.output,
                self.source,
                self.cal_rows,
                self.base,
                self.cfg,
                self.comparison,
                imu_mode=self.recorded_mode,
            )
            self.notify(f"已保存静止采样、误差和参数 · {path.name}")
        except (OSError, ValueError, csv.Error) as exc:
            self.notify(str(exc), True)

    def toggle_record(self):
        if self.disconnecting or self.closing:
            return
        if self.recorder:
            self.stop_record()
        elif self.engine and self.mode:
            try:
                self.recorder = xy_data.Recorder(
                    self.output, self.source, self.engine, imu_mode=self.recorded_mode
                )
                self.record_error = ""
                self.notify(f"正在记录 · {self.recorder.folder.name}")
            except (OSError, ValueError, csv.Error) as exc:
                self.record_error = str(exc)
                self.notify(f"无法开始记录 · {exc}", True)
        self.update_ui()

    def stop_record(self, failure=None):
        if self.recorder:
            rec, self.recorder = self.recorder, None
            try:
                rec.close()
            except (OSError, ValueError, csv.Error) as exc:
                failure = failure or exc
            if failure is not None:
                self.record_error = str(failure) or type(failure).__name__
                self.notify(f"记录写入失败 · {self.record_error}", True)
            elif rec.count:
                self.notify(f"已保存 XY 数据 · {rec.count} 组 · {rec.folder.name}")
            else:
                self.notify("未采集到数据，未保存记录")

    def open_output(self):
        try:
            self.output.mkdir(parents=True, exist_ok=True)
            if not QDesktopServices.openUrl(
                QUrl.fromLocalFile(str(self.output.resolve()))
            ):
                self.notify("记录目录无法打开", True)
        except OSError as exc:
            self.notify(str(exc), True)

    def save_recent(self):
        if self.recent.blocks:
            try:
                self.recent.save(self.output, self.source, self.base, imu_mode=self.recorded_mode)
                self.autosave_error = ""
            except (OSError, ValueError, csv.Error) as exc:
                self.recent = xy_data.Recent()
                self.autosave_error = str(exc) or type(exc).__name__

    @Slot(object)
    def feed(self, rows):
        if not self.mode:
            return
        self.arrival = time.perf_counter()
        for row in rows:
            t = row[0]
            if self.last is not None and not 0 <= t - self.last <= MAX_GAP:
                self.interrupt("检测到采样间断")
            if self.disconnecting and not self.engine:
                break
            if self.lost:
                self.lost = False
                self.begin_calibration()
                self.read_imu_mode()
            self.last = t
            self.count += 1
            self.rate_window.append(t)
            if self.pending is not None:
                self.pending.append(row)
                if t - self.pending[0][0] >= self.target - 0.00001:
                    self.accept_baseline()
                continue
            block = self.recent.add(self.engine, row) if self.mode == "serial" else None
            point = self.engine.step(row)
            if block is not None:
                block.append((row, point))
            if not self.history:
                self.origin = point.t
            self.history.append(point)
            if self.shapes.drawing and not self.disconnecting:
                self.shapes.feed(point)
            if self.recorder:
                try:
                    self.recorder.append(row, point)
                except (OSError, ValueError, csv.Error) as exc:
                    self.stop_record(exc)
        self.redraw = True

    def freeze_view(self):
        frozen = self.freeze.isChecked()
        if frozen:
            self.render_points(bool(self.mode and self.engine))
        self.freeze.setText("继续" if frozen else "冻结")
        self.freeze.setAccessibleName(self.freeze.text())
        self.freeze.setToolTip(
            "恢复曲线更新和通道选择"
            if frozen
            else "只冻结调试曲线和实时里程计视图，本轮笔迹、采集与队列继续更新"
        )
        self.freeze.setIcon(icon("play" if frozen else "pause"))
        for b in (
            *self.estimator.buttons(),
            self.channel,
            self.span,
            self.scale,
            self.original,
            self.canvas_zero,
        ):
            b.setEnabled(not frozen)
        self.redraw = True

    @property
    def path(self):
        return self.plots.currentWidget()

    def toggle_path(self):
        self._show_round(self.path is self.live_path)

    def _show_round(self, show):
        # Only an explicit request opens the live estimator. Stopping the
        # stroke never switches plots, changes the range or moves the origin.
        self.plots.setCurrentWidget(self.round_path if show else self.live_path)
        self.view_round.setText("看里程计" if show else "查看本轮")
        self.view_round.setAccessibleName(self.view_round.text())
        if show:
            title = "本轮轨迹"
            tip = "从开始绘制时的 (0, 0) 起记录笔迹，停止绘制后保留原图"
        else:
            title = ("连续对照", "短程回算", "XY 里程计")[self.estimator.checkedId()]
            tip = "相对于当前画布原点的位移，累计路程由里程计独立统计"
        self.position_title.setText(title + "  /  mm")
        self.position_title.setToolTip(tip)
        self._update_coords()

    def _update_coords(self):
        plot = self.path
        if not len(plot.data):
            for item in self.coords:
                item.setText("—")
            return
        xy = plot.data[-1, 1:3]
        for item, value in zip(self.coords, xy):
            item.setText(f"{value:+.2f}")

    def select_estimator(self, index):
        self.original.setVisible(index == 1)
        self._show_round(False)
        self.redraw = True
        self.update_ui()

    def zero_position(self):
        if self.engine and self.mode and not self.recorder and not self.disconnecting:
            self.save_recent()
            self.demo_start = None
            self.engine.zero()
            self._clear_track()
            self.notify("里程计已归零 · 位置、速度与路程已清零，保留静止校准")
            self.update_ui()

    def _set_canvas_origin(self, point):
        # USB batches can share a timestamp. Count samples to clip the view,
        # and keep the Point so short-range corrections also update the origin.
        self.canvas_origin = (self.count, point) if point is not None else None
        self.redraw = True

    def zero_canvas(self):
        if not self.history or self.freeze.isChecked() or self.disconnecting or self.lost:
            return
        self._show_round(False)
        self._set_canvas_origin(self.history[-1])
        self.notify("画布已归零 · 保留里程计、历史轨迹和当前识别状态")
        self.update_ui()

    def transfer_finished(self):
        if self.closing:
            QTimer.singleShot(0, self.close)
        else:
            self.update_ui()

    def confirm_stop(self):
        if self.engine and self.mode and not self.recorder and not self.disconnecting:
            self.save_recent()
            self.engine.stop_here()
            self.notify("已保留位置并清零速度 · 绘制与队列状态不变")

    def mark_shape(self):
        """Space and the button are the only delimiters of a live stroke."""
        if self.closing or self.disconnecting or self.lost:
            return
        if self.stroke_state == StrokeState.DRAWING:
            stroke = self.shapes.finish()
            if stroke is None:
                self.notify("本轮没有有效采样，请重新绘制", True)
            else:
                self._submit_result(stroke)
        elif self.stroke_state in (StrokeState.READY, StrokeState.REVIEWABLE) and self.mode:
            self.round_id += 1
            self.freeze.setChecked(False)
            self.freeze_view()
            self.reviewed = None
            self.live_round = self.mode == "serial"
            point = self.history[-1] if self.history else None
            self._set_canvas_origin(point)
            self.shapes.begin(point)
            self.round_path.set_data([])
            self._show_round(True)
            self.drawing.clear_preview()
            if self.interactive_demo:
                self.demo_start = self.index
            self.notify("已从当前位置开始绘制 · 停稳后点击停止绘制或按空格")
        self.update_ui()

    def _submit_result(self, stroke, *, selected_rows=None):
        # Install the measured and fitted layers before any automatic dispatch.
        # A review keeps its own selection in the coordinate system of the full stroke.
        rows = stroke.plot_rows if selected_rows is None else selected_rows
        self.round_path.set_data(
            rows, context=self.shapes.completed.plot_rows[:, 1:], outline=stroke.outline,
            start_prediction=stroke.predicted_start_points, prediction=stroke.predicted_points,
        )
        if self.path is self.round_path:
            self._update_coords()
        error = drawing_error(stroke.result)
        if error:
            action = "可分段识别或直接开始下一轮" if self._can_review() else "请重新绘制"
            self.notify(f"{error} · {action}", True)
        elif not self.live_round:
            self.drawing.preview(stroke.result)
            self.notify("模拟和回放结果仅供预览，不加入运动队列")
        elif self.mode == "serial" and not self.closing and not self.disconnecting:
            source = "分段复核" if self.reviewed else "整笔识别"
            if stroke.has_prediction:
                source = "预测复核"
            job = self.drawing.enqueue(stroke.result, round_id=self.round_id, source=source)
            if job:
                self.notify(f"任务 #{job.number:03d} 已加入运动队列 · 可继续绘制下一笔")

    def _can_review(self):
        return (
            self.shapes.completed is not None
            and self.reviewed is None
            and len(self.shapes.completed.points) >= 2
            and bool(drawing_error(self.shapes.result))
            and not self.disconnecting
            and not self.lost
            and not self.closing
            and (not self.live_round or self.mode == "serial")
        )

    def review_shapes(self):
        if self.stroke_state != StrokeState.REVIEWABLE:
            return
        captured = self.shapes.completed
        self._show_round(True)
        dialog = ShapeReview(captured, self, confirm=self.live_round)
        self._reviewing = True
        try:
            # The modal loop still processes incoming batches, gaps and emergency stops.
            if dialog.exec() and captured is self.shapes.completed and self._can_review():
                selected = dialog.selection()
                if selected and not drawing_error(selected.result):
                    self.reviewed = selected
                    self._show_round(True)
                    self._submit_result(selected, selected_rows=dialog.selected_rows)
                    self.update_ui()
        finally:
            self._reviewing = False
            dialog.deleteLater()

    def update_shapes(self, ready):
        tracker = self.shapes
        active = tracker.drawing
        self.shape_review.setEnabled(self._can_review())
        self.shape_mark.setEnabled((ready or active) and not self.disconnecting and not self.closing)
        mark = "停止绘制" if active else "开始绘制"
        if self.shape_mark.text() != mark:
            self.shape_mark.setText(mark)
            self.shape_mark.setAccessibleName(mark)
            self.shape_mark.setToolTip(
                "停稳后按空格结束本轮并识别完整轨迹" if active
                else "以当前位置为画布原点并开始采集（空格）"
            )
            self.shape_mark.setIcon(icon("square" if active else "pen-tool", "white"))
            self.shape_mark.setObjectName("danger" if active else "primary")
            self.shape_mark.style().polish(self.shape_mark)

        status = details = ""
        corrected = False
        stroke = self.reviewed or tracker.completed
        if active:
            name = "绘制中"
            info = "停稳后按空格结束绘制" if self.mode else "回放结束，点击停止绘制进行识别"
            points = tracker.points
            if tracker.samples:
                seconds = tracker.samples[-1].t - tracker.samples[0].t
                status = f"采集中  {seconds:.1f} s"
            if self.interactive_demo and self.demo_start is not None:
                info = ("正在模拟画圆，请等待停稳" if self.index - self.demo_start < 275
                        else "模拟圆已画完，请点击停止绘制")
        elif stroke:
            result = stroke.result
            points = stroke.points
            corrected = stroke.corrected
            name = result.name
            error = drawing_error(result)
            if error:
                status = "未加入队列"
                action = "分段识别或重画" if self._can_review() else "请重新绘制"
                info = f"{error} · {action}"
            else:
                status = "分段识别成功" if self.reviewed else "识别成功"
                info = result.size_text
            if stroke.has_prediction:
                info = f"含预测 · {info}"
            elif corrected:
                info = f"回算识别 · {info}"
            start = 0 if self.reviewed else stroke.start
            length, gap = stroke.pen_metrics
            details = (
                f"本轮区间 {stroke.start - start:.2f} – {stroke.end - start:.2f} s\n"
                f"笔迹路程 {length:.1f} mm  ·  首尾间距 {gap:.1f} mm"
            )
        elif ready:
            name, points = "等待绘制", ()
            info = "点击开始绘制，模拟一圈圆形" if self.interactive_demo else "点击开始绘制或按空格"
        elif self.pending is not None:
            name, info, points = "等待校准", "请保持手持静止", ()
        else:
            name, info, points = "等待数据", "连接 IMU 或选择模拟输入", ()
        if stroke and not drawing_error(stroke.result):
            if result.kind == "circle":
                summary = f"圆心 (100, 100) · {result.direction_text}整圆"
            else:
                summary = f"重心 (100, 100) · {len(result.vertices_mm)} 段直线闭合"
            mode = "实机" if self.live_round else "仅预览"
            self.outline.setText(f"{mode}  ·  {summary}")
        else:
            self.outline.setText(
                "选取有效区间，确认后识别本段" if self._can_review() else
                "模拟和回放仅预览" if self.mode in ("demo", "csv") else
                "实机识别成功后自动加入运动队列"
            )
        self.shape_status.setText(status)
        self.shape_status.setVisible(bool(status))
        source = "本轮笔迹" if active or stroke else "XY 里程计"
        tip = f"{name}  ·  {source} · {info}\n{details}".strip()
        self.shape_name.setText(name)
        self.shape_detail.setText(info)
        for widget in (self.shape_name, self.shape_detail):
            widget.setToolTip(tip)
        outline = self.round_path.outline
        self.shape_preview.setToolTip(f"{tip}\n{outline.interpolation_text}" if outline else tip)
        if self.round_path.range_mm != self.scale.currentData():
            self.round_path.range_mm = self.scale.currentData()
            self.round_path.update()
        if points is not self.preview_points or len(points) != self.preview_count:
            self.preview_points, self.preview_count = points, len(points)
            # The drawing surface and its thumbnail share the full, append-only
            # pen samples. A rolling history or a stop correction cannot rewrite them.
            if active:
                rows = tracker.plot_rows()
                self.round_path.set_data(rows, context=rows[:, 1:] if len(rows) else None)
                if self.path is self.round_path:
                    self._update_coords()
            preview = self.round_path.data[:, 1:] if points else ()
            self.shape_preview.context = self.round_path.context if self.reviewed else None
            self.shape_preview.set_data(
                preview, corrected=corrected, start_prediction=self.round_path.start_prediction,
                prediction=self.round_path.prediction, outline=self.round_path.outline,
            )
        self.shape_preview.setVisible(bool(points))

    def tick(self):
        now = time.perf_counter()
        if self.interactive_demo and self.replay is not None:
            # Reuse the 100 Hz stationary lead-in while waiting for the user.
            # The clock remains monotonic across successive practice circles.
            end = min(self.index + 500, int((now - self.opened) * 100) + 1)
            if end > self.index:
                ticks = np.arange(self.index, end)
                source = ticks % 500
                if self.demo_start is not None:
                    offset = ticks - self.demo_start
                    source = np.where(offset < 400, offset + 500, source)
                rows = self.replay[source].copy()
                rows[:, 0] = ticks * 0.01
                self.feed(rows)
                self.index = end
        elif self.replay is not None:
            end = min(
                self.index + 500,
                np.searchsorted(self.replay_clock, now - self.opened, side="right"),
            )
            if end > self.index:
                self.feed(self.replay[self.index : end])
                self.index = end
            if self.index >= len(self.replay):
                self.finish_source(f"{self.short_source()}结束 · {self.count:,} 组")
        elif (
            self.reader
            and not self.disconnecting
            and now - (self.arrival or self.opened) > (0.5 if self.arrival else 3)
        ):
            self.interrupt("未收到连续六轴数据")
        self.update_ui()

    def update_ui(self):
        self.update_mode_label()
        active = bool(self.mode)
        ready = self.imu_state == ImuState.TRACKING
        self.update_shapes(ready)
        recording = bool(self.recorder)
        n = self.rate_window
        rate = (
            (len(n) - 1) / (n[-1] - n[0]) if len(n) > 1 and n[-1] - n[0] > 0.04 else 0
        )
        hz = f"  ·  {rate:.0f} Hz" if ready and rate else ""
        self.link.setText(
            f"{self.short_source()}  ·  {self.imu_state.value}{hz}" if active
            else "离线 · 历史数据" if self.count else "离线"
        )
        self.connect.setText(
            "断开 IMU"
            if self.mode == "serial"
            else "结束回放"
            if active
            else "连接 IMU"
        )
        self.connect.setEnabled(not self.disconnecting)
        self.connect.setIcon(icon("unplug" if active else "plug", "white"))
        for b in (self.port, self.scan):
            b.setEnabled(not active)
        for b in (self.load, self.demo):
            b.setEnabled(not active)
        self.calibrate.setEnabled(not recording and not self.disconnecting)
        self.calibrate.setText(
            "重新采样" if self.pending is not None else "开始静止采样"
        )
        self.duration.setEnabled(
            not recording and self.pending is None and not self.disconnecting
        )
        self.record.setEnabled((ready or recording) and not self.disconnecting)
        self.record.setText("停止记录" if recording else "开始记录")
        for action in (self.connect, self.record, self.calibrate):
            if action.accessibleName() != action.text():
                action.setAccessibleName(action.text())
                action.setToolTip(action.text())
        self.rec_state.setText(
            f"记录中   {self.recorder.count:,} 组"
            if recording
            else "记录写入失败"
            if self.record_error
            else "自动保存失败"
            if self.autosave_error
            else (
                f"自动缓存 · {xy_data.RECENT_SECONDS} s"
                if self.mode == "serial" and ready
                else ""
            )
        )
        self.rec_state.setToolTip(
            "\n".join(filter(None, (self.record_error, self.autosave_error)))
        )
        has_track = bool(self.history) and not self.disconnecting and not self.lost
        self.freeze.setEnabled(has_track)
        self.canvas_zero.setEnabled(has_track and not self.freeze.isChecked())
        self.zero.setEnabled(ready and not recording)
        self.stop_here.setEnabled(ready and not recording)
        self.recommend.setEnabled(
            bool(self.base and not recording and self.pending is None)
        )
        self.save.setEnabled(self.comparison is not None and self.pending is None)
        for box in (*self.edits.values(), self.zupt):
            box.setEnabled(not recording and self.pending is None)
        self.tilt_assist.setEnabled(
            not recording and not self.shapes.drawing and not self.disconnecting
        )
        for field, value in zip(
            self.stats.values(),
            (
                f"{rate:.1f} Hz" if rate else "—",
                f"{self.count:,}",
                f"{self.history[-1].t - self.origin:.2f} s"
                if self.history
                else "0.00 s",
            ),
        ):
            field.setText(value)
        errors = self.errors if self.reader or self.source.startswith("COM") else "—"
        self.link_counts.setText(f"中断 {self.gaps}  ·  校验错误 {errors}")
        if self.pending is not None:
            secs = self.pending[-1][0] - self.pending[0][0] if self.pending else 0.0
            self.progress.setValue(round(100 * secs / self.target))
            if self.pending:
                self.cal_state.setText(
                    f"静止采样   {secs:.1f} / {self.target} s   ·   {len(self.pending)} 组"
                )
                if self.tabs.currentIndex() == 1:
                    a = np.asarray(self.pending)
                    self.noise.set_data(
                        np.column_stack(
                            (a[:, 0] - a[0, 0], (a[:, 1:3] - a[:, 1:3].mean(0)) * 1000)
                        )
                    )
                    self.cal_source.setText("采样中 · 机身轴去均值")
            self.motion.setText("断流" if self.lost else "校准中")
            self.baseline_info.setText(self.cal_state.text())
        elif self.base:
            source = ("设备倾角" if self.cfg.tilt_assist and self.engine
                      and self.engine.using_board else "六轴推算")
            detail = (
                f"相对 {RELATIVE_HZ:g} Hz"
                if self.estimator.checkedId() == 0
                else f"本段 {self.engine.pen.age:.1f} s"
                if self.estimator.checkedId() == 2 and self.engine
                else f"基准 {self.base.duration:.1f} s"
            )
            self.baseline_info.setText(
                f"{source}   ·   {detail}   ·   死区 {self.cfg.deadband:.1f} mg"
            )
        if not active:
            self.motion.setText("历史" if self.history else "待连接")
        elif self.disconnecting:
            self.motion.setText("断开中")
        elif ready and self.freeze.isChecked():
            self.motion.setText("已冻结")
        if (
            self.redraw
            and not self.freeze.isChecked()
        ):
            self.render_points(ready)
            self.redraw = False

    def render_points(self, ready):
        channel = self.channel.currentIndex()
        timing = channel == 4
        for label, text in zip(
            self.trace_labels, ("到达", "积分") if timing else ("X", "Y")
        ):
            label.setText("━  " + text)
        if not self.history:
            self.live_path.set_data([])
            self._update_coords()
            self.trace.set_data([])
            for item in self.kin.values():
                item.setText("—")
            if ready:
                self.motion.setText("已归零")
            return
        p = self.history[-1]
        index = self.estimator.checkedId()
        short = index == 1
        prefix = ("rel_", "", "pen_")[index]
        start = self.engine.stroke_start if self.engine else None
        expired = start is not None and p.t - start > 15
        if ready:
            self.motion.setText(
                TRACKING_LABELS[self.engine.tracking_state]
                if index == 2
                else "已停稳"
                if p.still and self.cfg.zupt
                else "静止"
                if p.still
                else "超出回算时长"
                if expired and short
                else "运动"
            )
        x, y, vx, vy, ax, ay = (
            getattr(p, prefix + key) for key in ("x", "y", "vx", "vy", "ax", "ay")
        )
        data = list(self.history)
        visible = data
        dx = dy = live_dx = live_dy = 0.0
        if self.canvas_origin is not None:
            index_at_zero, anchor = self.canvas_origin
            visible = data[-(self.count - index_at_zero + 1) :]
            dx, dy = getattr(anchor, prefix + "x"), getattr(anchor, prefix + "y")
            live_dx, live_dy = anchor.live_x, anchor.live_y
            x, y = x - dx, y - dy
        distance = None
        if self.engine:
            distance = (
                self.engine.rel_distance,
                self.engine.distance,
                self.engine.pen.distance,
            )[index]
        for item, value in zip(
            self.kin.values(),
            (
                f"{vx:+.1f} mm/s",
                f"{vy:+.1f} mm/s",
                f"{ax:+.1f} mm/s²",
                f"{ay:+.1f} mm/s²",
                f"{distance:.2f} mm" if distance is not None else "—",
                f"{np.hypot(x, y):.2f} mm",
            ),
        ):
            item.setText(value)
        self.live_path.range_mm = self.scale.currentData()
        stride = max(1, len(visible) // 2400)
        self.live_path.show_original = short and self.original.isChecked()
        self.live_path.set_data(
            [
                (
                    v.t - self.origin,
                    getattr(v, prefix + "x") - dx,
                    getattr(v, prefix + "y") - dy,
                )
                if not short
                else (
                    v.t - self.origin,
                    v.x - dx,
                    v.y - dy,
                    v.live_x - live_dx,
                    v.live_y - live_dy,
                    start is not None and v.t > start,
                )
                for v in [*visible[:-1:stride], p]
            ]
        )
        if self.path is self.live_path:
            self._update_coords()
        if timing:
            self.trace.set_data(
                [
                    (v.t - self.origin, (v.t - previous.t) * 1000, v.sample_dt_s * 1000)
                    for previous, v in pairwise(data)
                    if p.t - v.t <= self.span.currentData()
                ]
            )
            return
        a, b = (("vx", "vy"), ("ax", "ay"), ("x", "y"), ("raw_x", "raw_y"))[channel]
        if channel != 3:
            a, b = prefix + a, prefix + b
        if channel == 2:
            data = visible
        else:
            dx = dy = 0.0
        sample = []
        for v in reversed(data):
            if p.t - v.t > self.span.currentData():
                break
            sample.append((v.t - self.origin, getattr(v, a) - dx, getattr(v, b) - dy))
        self.trace.set_data(sample[::-1])

    def closeEvent(self, event):
        self.closing = True
        self.recompute.stop()
        self.timer.stop()
        self.replay = self.replay_clock = None
        if not self.reader:
            self.stop_record()
            self.save_recent()
        if self.reader or self.worker or self.drawing.busy or self.session.busy:
            event.ignore()
            self.setEnabled(False)
            if self.reader:
                self.disconnecting = True
                self.reader.cancel.set()
            return
        super().closeEvent(event)
