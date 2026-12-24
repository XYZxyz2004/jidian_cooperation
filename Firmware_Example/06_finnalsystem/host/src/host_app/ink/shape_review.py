"""Review part of a captured XY path without touching the running estimator."""

import numpy as np
from PySide6.QtCore import QRectF, QSignalBlocker, Qt
from PySide6.QtGui import QPainter
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QDoubleSpinBox,
    QGridLayout,
    QHBoxLayout,
    QSizePolicy,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from .shape_packet import ShapePacket
from .shapes import (
    OPEN_STROKE, SHAPE_IDS, Stroke, drawing_error, manual_path, pen_metrics, recognize,
    standard_outline,
)
from .tail_prediction import predict_ends
from .ui import BLUE, STYLE, button, label, rule
from .xy_plots import (
    AMBER, GREEN, VIOLET, draw_endpoints, draw_interpolation, draw_outline, draw_outline_key,
    draw_predictions, fit_xy, stroke,
)


class StrokePreview(QWidget):
    """Draw the measured points at equal XY scale, with an optional fixed background."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.data = np.empty((0, 2))
        self.context = None
        self.outline = None
        self.reserve_tail = False
        self.start_prediction = None
        self.prediction = None
        self.setAccessibleName("XY 原始笔迹，绿色起点，蓝色终点")

    def set_data(self, xy, *, corrected=False, start_prediction=None, prediction=None, outline=None):
        self.outline = outline
        source = "，尺寸采用回算估计" if corrected else ""
        self.start_prediction = start_prediction
        self.prediction = prediction
        if start_prediction is not None:
            source += "，紫色虚线为起点前预测"
        if prediction is not None:
            source += "，橙色虚线为终点后预测"
        if outline is not None:
            source += "，玫红虚线为标准轮廓，十字重心对应平台中心 (100, 100) mm"
            source += "，" + outline.interpolation_text
        self.setAccessibleName(f"本轮笔迹，绿色起点，蓝色终点{source}")
        points = np.asarray(xy, dtype=float).reshape(-1, 2)
        self.data = points.copy() if points.flags.writeable else points
        self.update()

    def paintEvent(self, event):
        if not np.isfinite(self.data).all():
            return
        w, h = self.width(), self.height()
        compact = min(w, h) < 100
        pad = 5 if compact else 17
        context = self.context
        if context is not None and not np.isfinite(context).all():
            context = None
        path = self.data if context is None else context
        if not len(path):
            return
        center, scale = fit_xy(path, w - 2 * pad, h - 2 * pad)
        # Reserve the same margin throughout review, including when no
        # prediction is available. Never fit the changing tail or selection.
        if self.reserve_tail:
            scale /= 1.2
        x, y = (self.data - center).T * scale
        x, y = x + w / 2, h / 2 - y
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        if context is not None:
            u, v = (context - center).T * scale
            stroke(p, u + w / 2, h / 2 - v, "#c3cede", 1.5)
        if not len(self.data):
            p.end()
            return
        stroke(p, x, y, BLUE, 1.6 if compact else 2.3)

        def px(u):
            return w / 2 + (u - center[0]) * scale

        def py(v):
            return h / 2 - (v - center[1]) * scale

        draw_outline(p, self.outline, px, py, compact=compact)
        draw_predictions(p, self.data, self.start_prediction, self.prediction, px, py,
                         1.6 if compact else 2.3)
        if self.outline is not None and self.reserve_tail and not compact:
            draw_outline_key(p, w)
        draw_endpoints(p, x, y, 2 if compact else 4)
        if self.outline is not None and not compact:
            draw_interpolation(p, self.outline, px, py, QRectF(4, 19, w - 8, h - 22))
        p.end()


class ShapeReview(QDialog):
    def __init__(self, rows, parent=None, *, corrected=None, confirm=False, samples=None):
        super().__init__(parent)
        self.setWindowTitle("分段识别 · 本轮轨迹")
        available = self.screen().availableGeometry()
        self.resize(min(706, available.width() - 24), min(570, available.height() - 48))
        self.setStyleSheet(
            STYLE
            + """
            QDoubleSpinBox {font:14px "Consolas"; padding:5px 7px;
                border:1px solid #ced9e6; border-radius:4px; background:#f8fafc;}
            QDoubleSpinBox:focus {border-color:#2359dc;}
            QSlider::groove:horizontal {height:4px; background:#dfe7f2; border-radius:2px;}
            QSlider::handle:horizontal {width:14px; margin:-5px 0;
                background:#2359dc; border-radius:7px;}
            QSlider::handle:horizontal:hover {background:#194bc4;}
            """
        )
        self.confirm = confirm
        captured = rows if isinstance(rows, Stroke) else None
        self.manual = captured is not None or samples is not None or confirm
        self.whole_result = None
        analysis = None
        if captured is not None:
            self.rows = captured.plot_rows
            self.whole_result = captured.result
            analysis = captured.corrected_points
        else:
            self.rows = np.array(rows, dtype=float, copy=True).reshape(-1, 3)
            if samples is not None:
                if len(samples) != len(self.rows):
                    raise ValueError("本轮轨迹与采样数量不一致")
                xy, use_short = manual_path(samples)
                if use_short:
                    analysis = xy
            elif corrected is not None:
                other = np.asarray(corrected, dtype=float).reshape(-1, 3)
                if len(other) and np.array_equal(other[:, 0], self.rows[:, 0]):
                    analysis = other[:, 1:]
        self.rows.setflags(write=False)
        # Both arrays have one row per sample. Only the pen trace can be drawn.
        self.using_corrected = analysis is not None
        self.analysis_xy = self.rows[:, 1:]
        if self.using_corrected:
            self.analysis_xy = np.array(analysis, dtype=float, copy=True).reshape(-1, 2)
            if len(self.analysis_xy) != len(self.rows):
                raise ValueError("本轮笔迹与识别采样数量不一致")
            self.analysis_xy.setflags(write=False)
        # Read both ends inclusively, including samples sharing one millisecond.
        self.times = np.rint(self.rows[:, 0] * 1000).astype(np.int64)
        lo, hi = (
            (int(self.times[0]), int(self.times[-1])) if len(self.times) else (0, 0)
        )
        # The visible history is short, but absolute milliseconds eventually
        # exceed QSlider's signed int range. Keep the spinboxes in plot time.
        self.offset_ms = 0 if -(2**31) <= lo <= hi < 2**31 else lo
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 14, 18, 14)
        layout.setSpacing(8)
        header = QHBoxLayout()
        self.name = label("", "result")
        self.reason = label("", "caption")
        header.addWidget(self.name)
        self.reason.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        header.addWidget(self.reason, 1)
        # This alternative must never replace the forecast controls while dragging.
        self.use_pen = QCheckBox("按蓝色笔迹识别")
        self.use_pen.setToolTip("回算未闭合且蓝色笔迹已闭合时，可切换到蓝色实测选段。")
        self.use_pen.setVisible(self.using_corrected)
        self.use_pen.toggled.connect(self._refresh_result)
        header.addWidget(self.use_pen)
        for text, color in (("○ 起点", GREEN), ("● 终点", BLUE)):
            key = label(text)
            key.setStyleSheet(f"color:{color};font-weight:600")
            header.addWidget(key)
        layout.addLayout(header)
        layout.addWidget(rule())
        self.preview = StrokePreview()
        self.preview.reserve_tail = True
        self.preview.context = self.rows[:, 1:]
        self.preview.setMinimumHeight(130)
        layout.addWidget(self.preview, 1)
        self.metrics = label("", "caption")
        self.metrics.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.metrics)
        self.command = label("", "reading")
        self.command.setAlignment(Qt.AlignCenter)
        self.command.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.command)
        # Qt normally derives the dialog minimum size from each new label.
        # Translated text and fallback glyphs must not move a slider under the mouse.
        for field in (self.metrics, self.command):
            field.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            field.setFixedHeight(field.fontMetrics().height() + 6)
        layout.addWidget(rule())
        controls = QGridLayout()
        controls.setVerticalSpacing(6)
        layout.addLayout(controls)
        self.sliders = []
        self.boxes = []
        for i, title in enumerate(("起点", "终点")):
            slider = QSlider(Qt.Horizontal)
            slider.setRange(lo - self.offset_ms, hi - self.offset_ms)
            slider.setTracking(True)
            slider.setSingleStep(10)
            slider.setPageStep(100)
            slider.setAccessibleName(title + "时间")
            box = QDoubleSpinBox()
            box.setDecimals(3)
            box.setRange(lo / 1000, hi / 1000)
            box.setSuffix(" s")
            box.setSingleStep(0.01)
            box.setKeyboardTracking(False)
            box.setAccessibleName(title + "秒数")
            controls.addWidget(label(title, "caption"), i, 0)
            controls.addWidget(slider, i, 1)
            controls.addWidget(box, i, 2)
            self.sliders.append(slider)
            self.boxes.append(box)
            slider.valueChanged.connect(
                lambda ms, k=i: self.select_time(k, ms + self.offset_ms)
            )
            box.valueChanged.connect(
                lambda s, k=i: self.select_time(k, round(s * 1000))
            )
        self.predict = QCheckBox("双端预测")
        self.predict.setChecked(True)
        self.predict.setToolTip("两端分别调节，随选区实时更新。取消勾选可只看实测笔迹，保留两端比例。")
        self.predict.toggled.connect(self._refresh_result)

        def add_extension(row, title, color):
            caption = label(f"┄ {title}")
            caption.setStyleSheet(f"color:{color};font-weight:600")
            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, 100)
            slider.setValue(100)
            slider.setTracking(True)
            slider.setAccessibleName(f"{title}预测长度，按建议长度百分比调整")
            slider.setToolTip(f"只调节{title}的预测长度。调至 0% 可单独关闭这一端。")
            slider.setStyleSheet(
                f"QSlider::handle:horizontal:enabled {{background:{color};}}"
                "QSlider::handle:horizontal:disabled {background:#c7d1dd;}"
            )
            slider.valueChanged.connect(self._refresh_result)
            readout = label("", "caption")
            readout.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            controls.addWidget(caption, row, 0)
            controls.addWidget(slider, row, 1)
            controls.addWidget(readout, row, 2)
            return slider, readout

        self.start_extension, self.start_extension_label = add_extension(2, "起点前", VIOLET)
        self.extension, self.extension_label = add_extension(3, "终点后", AMBER)
        # The time boxes and readouts share a column that never resizes on drag.
        self.extension_label.ensurePolished()
        readout_width = self.extension_label.fontMetrics().horizontalAdvance("100% · 123.4 mm")
        controls.setColumnMinimumWidth(2, max(144, readout_width + 4))
        controls.setColumnStretch(1, 1)
        footer = QHBoxLayout()
        footer.addWidget(self.predict)
        hint = (
            "灰色为整笔，蓝色为选段"
            if self.manual else "当前为轨迹快照，采集可继续"
        )
        note = label(hint, "minor")
        note.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        footer.addWidget(note, 1)
        reset = button("完整轨迹", "rotate-ccw", self.reset_range)
        close = button("关闭", "x", self.reject if self.manual else self.accept)
        actions = [reset, close]
        self.confirm_button = None
        if self.manual:
            self.confirm_button = button(
                "确认加入" if confirm else "确认预览",
                "check",
                self.accept,
                "primary",
                "加入统一运动队列，平台就绪后自动执行" if confirm else "只预览，不下发",
                color="white",
            )
            actions.append(self.confirm_button)
        for action in actions:
            action.setAutoDefault(False)
            footer.addWidget(action)
        layout.addLayout(footer)
        self.reset_range()

    def reset_range(self):
        with QSignalBlocker(self.use_pen):
            self.use_pen.setChecked(False)
        self.set_range(
            self.sliders[0].minimum() + self.offset_ms,
            self.sliders[1].maximum() + self.offset_ms,
        )

    def _interval_ms(self):
        return tuple(s.value() + self.offset_ms for s in self.sliders)

    def selection(self):
        """Return the displayed selection in plot-relative seconds."""
        start, end = (ms / 1000 for ms in self._interval_ms())
        corrected = self._corrected_selection()
        return Stroke(
            self.recognition,
            self.selected_rows[:, 1:].tolist(),
            start,
            end,
            times=self.selected_rows[:, 0].tolist(),
            corrected=corrected,
            corrected_points=self.selected_analysis.tolist() if corrected else None,
            predicted_points=None if self.prediction is None else self.prediction.tolist(),
            predicted_start_points=None if self.start_prediction is None else self.start_prediction.tolist(),
        )

    def accept(self):
        if self.confirm_button is None or self.confirm_button.isEnabled():
            super().accept()

    def select_time(self, index, ms):
        start, end = self._interval_ms()
        if index == 0:
            self.set_range(ms, max(ms, end))
        else:
            self.set_range(min(start, ms), ms)

    def set_range(self, start, end):
        for ms, slider, box in zip((start, max(start, end)), self.sliders, self.boxes):
            with QSignalBlocker(slider), QSignalBlocker(box):
                value = min(
                    slider.maximum(), max(slider.minimum(), ms - self.offset_ms)
                )
                slider.setValue(value)
                box.setValue((value + self.offset_ms) / 1000)
        start, end = self._interval_ms()
        first = self.times.searchsorted(start, side="left")
        last = self.times.searchsorted(end, side="right")
        self.selected_rows = self.rows[first:last]
        self.selected_analysis = self.analysis_xy[first:last]
        whole = first == 0 and last == len(self.rows)
        xy = self.selected_rows[:, 1:]
        self.measured_result = (
            self.whole_result if whole and self.whole_result is not None
            else recognize(self.selected_analysis, pen_points=xy if self.using_corrected else None)
        )
        self.head, self.tail, self.prediction_hint = predict_ends(xy)
        # A long capture may have poor stop correction on a short subinterval.
        # If the visible selection is already closed, offer manual review of
        # those exact samples instead of guessing an extension or auto-queuing.
        self.pen_result = None
        if self.using_corrected and self.measured_result.reason == OPEN_STROKE:
            visible = recognize(xy)
            if not drawing_error(visible) and visible.gap < 0.05 * visible.length:
                self.pen_result = visible
        self.use_pen.setEnabled(self.pen_result is not None)
        if self.pen_result is None:
            with QSignalBlocker(self.use_pen):
                self.use_pen.setChecked(False)
        self._refresh_result()

    def _corrected_selection(self):
        return (self.using_corrected and self.start_prediction is None
                and self.prediction is None and not self.use_pen.isChecked())

    def _refresh_result(self):
        start, end = self._interval_ms()
        xy = self.selected_rows[:, 1:]
        enabled = self.predict.isChecked()

        # Both overlays run outwards from their respective measured anchors.
        # Trends for distant gaps stay visual. Keep an existing measured match.
        def portion(model, slider, readout):
            slider.setEnabled(enabled)
            percent = slider.value()
            if not enabled or not percent:
                detail = "已关闭"
            elif model is None:
                detail = "无预测"
            else:
                detail = f"{model.length * percent / 100:.1f} mm"
            readout.setText(f"{percent}% · {detail}")
            hint = self.prediction_hint if enabled and percent else ""
            readout.setToolTip(hint or readout.text())
            return model.portion(percent) if enabled and percent and model is not None else None

        before = portion(self.head, self.start_extension, self.start_extension_label)
        after = portion(self.tail, self.extension, self.extension_label)
        can_extend = self.pen_result is None and self.measured_result.kind not in SHAPE_IDS
        self.start_prediction = before if can_extend and self.head and not self.head.preview_only else None
        self.prediction = after if can_extend and self.tail and not self.tail.preview_only else None
        extended = self.start_prediction is not None or self.prediction is not None
        corrected = self._corrected_selection()
        result = self.measured_result
        if extended:
            # Reverse the start extension only for classification. Never add it
            # to measured rows or synthesize samples on the time axis.
            parts = [xy]
            if self.start_prediction is not None:
                parts.insert(0, self.start_prediction[::-1])
            if self.prediction is not None:
                parts.append(self.prediction)
            first_measured = len(self.start_prediction) if self.start_prediction is not None else 0
            result = recognize(np.vstack(parts), start_index=first_measured)
        elif self.use_pen.isChecked() and self.pen_result is not None:
            result = self.pen_result
        self.recognition = result
        self.preview.set_data(
            xy, corrected=corrected, start_prediction=before, prediction=after,
            outline=standard_outline(result, xy, self.selected_analysis if corrected else None),
        )
        self.name.setText(result.name)
        detail = result.reason or result.size_text
        source = "回算识别" if corrected else "原始笔迹"
        if extended:
            if self.start_prediction is not None and self.prediction is not None:
                source = "含双端预测"
            else:
                source = "含起点前预测" if self.start_prediction is not None else "含终点后预测"
        self.reason.setText(f"{source} · {detail}")
        self.reason.setToolTip(self.reason.text())
        error = drawing_error(result)
        if self.confirm_button is not None:
            self.confirm_button.setEnabled(not error)
        if result.kind in SHAPE_IDS and not error:
            mode = "待确认" if self.confirm else "仅预览"
            packet = ShapePacket.from_result(result)
            path = packet.path
            x, y = path.endpoint
            location = f"起止点 ({x:.2f}, {y:.2f}) mm"
            if result.kind == "circle":
                location += f" · {result.direction_text}"
            self.command.setText(f"{mode} · {len(path.segments)} 段 · {path.speed} mm/s · {location}")
            self.command.setToolTip(
                f"{packet.route_text}\n首段 02 定位到起点，已到位时跳过。\n速度与路径记录\n{packet.hex_text}"
            )
        else:
            message = error or "此选段没有可发送的路径"
            if result.reason == OPEN_STROKE:
                if self.pen_result is not None:
                    message = "蓝色笔迹已接近闭合，可在上方选择按蓝色笔迹识别"
                elif enabled and (before is not None or after is not None) and not extended:
                    message = "虚线仅预览两端走势，请调整实测起止点"
                elif enabled and (self.head or self.tail):
                    message = "向右拖动预测滑块，或重新选择起止点"
                elif self.head or self.tail:
                    message = "勾选「双端预测」后，可拖动滑块调整两端延伸长度"
                else:
                    message = "请调整起止点或重新绘制"
            self.command.setText(message)
            self.command.setToolTip("")
        length, gap = pen_metrics(xy)
        self.metrics.setText(
            f"时长 {(end - start) / 1000:.3f} s · {len(xy):,} 点 · "
            f"路程 {length:.1f} mm · 首尾间距 {gap:.1f} mm"
            + (f" · 预测后间距 {result.gap:.1f} mm" if extended else "")
        )
        self.metrics.setToolTip(self.metrics.text())
