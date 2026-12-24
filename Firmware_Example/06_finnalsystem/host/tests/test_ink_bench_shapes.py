"""Exercise manual stroke capture, failed-stroke review and source isolation."""

import os
import tempfile
import time
import unittest
from collections import deque
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtCore import Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from host_app.ink import xy_data
from host_app.ink.shape_review import ShapeReview
from host_app.ink.shapes import SHAPE_IDS, recognize
from host_app.ink.xy import G, Plane
from host_app.ui.fusion_window import FusionWindow as Window
from tools.recognition_replay import reference


class BenchShapeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        root = Path(__file__).resolve().parents[1] / "output" / "_tmp"
        root.mkdir(parents=True, exist_ok=True)
        output = self.enterContext(tempfile.TemporaryDirectory(dir=root, prefix="ink-shape-"))
        self.enterContext(
            patch("host_app.ink.bench.list_ports.comports", return_value=[])
        )
        self.serial = self.enterContext(patch("serial.Serial"))
        self.w = Window(Path(output))
        # Qt's offscreen platform needs a mapped virtual window for QShortcut.
        # Keep the real desktop hidden when exercising the Windows backend.
        self.w.setAttribute(
            Qt.WA_DontShowOnScreen, self.app.platformName() != "offscreen"
        )
        self.w.show()
        self.w.timer.stop()
        self.app.processEvents()
        self.rows = xy_data.demo(circle=True)

    def tearDown(self):
        self.serial.assert_not_called()
        self.w.close()
        deadline = time.monotonic() + 4
        while self.w.isVisible():
            self.app.processEvents()
            time.sleep(0.003)
            self.assertLess(time.monotonic(), deadline)

    def calibrate(self, mode="serial"):
        w = self.w
        w.reset_source(mode, "IMU-MOCK" if mode == "serial" else mode)
        w.update_ui()
        self.assertFalse(w.shape_mark.isEnabled())
        w.feed(self.rows[:400])
        w.update_ui()
        self.assertTrue(w.shape_mark.isEnabled())
        self.assertFalse(w.shapes.drawing)

    def capture(self, points):
        """Feed exact XY samples to isolate stroke controls from IMU integration."""
        w = self.w
        origin = w.history[-1]
        w.shape_mark.click()
        self.assertTrue(w.shapes.drawing)
        for i, (x, y) in enumerate(points[1:], start=1):
            w.shapes.feed(replace(
                origin, t=origin.t + i / 100, pen_x=origin.pen_x + x,
                pen_y=origin.pen_y + y, x=origin.x + x, y=origin.y + y,
                still=False, pen_state="inertial",
            ))
        self.assertIsNone(w.shapes.completed)
        w.update_ui()
        before = w.path.data.copy()
        np.testing.assert_allclose(before[:, 1:], points, atol=1e-8)
        np.testing.assert_array_equal(w.shape_preview.data, before[:, 1:])
        w.shape_mark.click()
        w.update_ui()
        np.testing.assert_array_equal(w.path.data, before)
        self.assertFalse(w.shapes.drawing)
        return w.shapes.completed

    def failed_round(self):
        self.calibrate()
        # One square followed by unwanted travel. Select only the square later.
        points = [(0, 0), (100, 0), (100, 100), (0, 100), (0, 0), (-100, 20)]
        stroke = self.capture(points)
        self.assertNotIn(stroke.result.kind, SHAPE_IDS)
        self.assertTrue(self.w.shape_review.isEnabled())
        self.assertFalse(self.w.drawing.queue)
        return points

    def test_independent_states_and_duplicate_round_after_job_deletion(self):
        from host_app.ink.bench import ImuState, StrokeState
        w = self.w
        self.assertEqual(w.imu_state, ImuState.OFFLINE)
        w.reset_source("serial", "IMU-MOCK")
        self.assertEqual(w.imu_state, ImuState.WAITING)
        w.feed(self.rows[:40])
        self.assertEqual(w.imu_state, ImuState.CALIBRATING)
        w.feed(self.rows[40:400])
        w.update_ui()
        self.assertEqual(w.imu_state, ImuState.TRACKING)
        self.assertEqual(w.stroke_state, StrokeState.READY)
        stroke = self.capture([(0, 0), (100, 0), (100, 100), (0, 100), (0, 0)])
        self.assertEqual(w.drawing.queue[0].round_id, w.round_id)
        self.assertEqual(w.drawing.queue[0].source, "整笔识别")
        w.drawing.clear_button.click()
        w._submit_result(stroke)
        self.assertFalse(w.drawing.queue)
        w.mark_shape()
        self.assertEqual(w.stroke_state, StrokeState.DRAWING)
        w.interrupt("采样中断")
        self.assertEqual(w.imu_state, ImuState.INTERRUPTED)
        self.assertEqual(w.stroke_state, StrokeState.WAITING)

    def test_main_label_and_preview_name_each_recognized_shape(self):
        w = self.w
        self.calibrate("csv")
        t = np.linspace(0, 2 * np.pi, 201)
        for name, points in (
            ("未识别", [(0, 0), (100, 0)]),
            ("矩形", [(0, 0), (100, 0), (100, 100), (0, 100), (0, 0)]),
            ("矩形", [(0, 0), (96, 0), (96, 52), (0, 52), (0, 0)]),
            ("三角形", [(0, 0), (90, 0), (20, 60), (0, 0)]),
            ("圆形", np.column_stack((80 * np.sin(t), 80 * (1 - np.cos(t))))),
            ("圆形", np.column_stack((50 * np.sin(t), 100 * (1 - np.cos(t))))),
            ("未识别", np.column_stack((90 * np.sin(t), 40 * np.sin(2 * t)))),
        ):
            with self.subTest(name=name):
                stroke = self.capture(points)
                self.assertEqual(w.shape_name.text(), name)
                self.assertIn("mm", w.shape_detail.toolTip())
                self.assertFalse(w.drawing.queue)
                if name == "未识别":
                    self.assertTrue(w.shape_review.isEnabled())
                else:
                    self.assertFalse(w.shape_review.isEnabled())
                    self.assertIn("mm", w.shape_detail.text())
                    self.assertTrue(w.drawing.command.text().startswith("路径预览"))
                np.testing.assert_array_equal(w.shape_preview.data, stroke.points)
                np.testing.assert_array_equal(w.path.data[:, 1:], stroke.points)
                if name == "圆形":
                    self.assertIn("半径", w.shape_detail.text())

    def test_idle_motion_and_closed_laps_do_not_start_or_finish_a_round(self):
        w = self.w
        self.calibrate()
        w.feed(self.rows[400:900])
        w.update_ui()
        self.assertFalse(w.shapes.drawing)
        self.assertIsNone(w.shapes.completed)
        self.assertFalse(w.drawing.queue)
        self.assertGreater(w.engine.pen.distance, 300)
        w.shape_mark.click()
        self.assertEqual(w.shape_mark.text(), "停止绘制")
        for offset in (4, 8):
            lap = self.rows[500:900].copy()
            lap[:, 0] += offset
            w.feed(lap)
            w.update_ui()
            self.assertTrue(w.history[-1].still)
            self.assertTrue(w.shapes.drawing)
            self.assertIsNone(w.shapes.completed)
            self.assertFalse(w.drawing.queue)
        w.shape_mark.click()
        self.assertEqual(w.shape_mark.text(), "开始绘制")
        self.assertFalse(w.shapes.drawing)
        self.assertIsNotNone(w.shapes.completed)

    def test_previous_replay_cannot_activate_capture_or_reporting_on_reconnect(self):
        w = self.w
        for mode in ("demo", "csv"):
            with self.subTest(mode=mode):
                self.calibrate(mode)
                w.shape_mark.click()
                w.feed(self.rows[400:900])
                w.shape_mark.click()
                self.assertEqual(w.shapes.completed.result.kind, "circle")
                self.assertEqual([s[0] for s in w.drawing.preview_packet.path.segments], [2, 5])
                w.finish_source("回放结束")
                self.calibrate()
                w.feed(self.rows[400:900])
                self.assertFalse(w.shapes.drawing)
                self.assertIsNone(w.shapes.completed)
                self.assertFalse(w.drawing.queue)
                w.finish_source("已断开")

    def test_oval_selection_shows_circle_radius_and_preserves_measured_outline(self):
        t = np.linspace(0, 2 * np.pi, 201)
        xy = np.column_stack((50 * np.sin(t), 100 * np.cos(t)))
        dialog = ShapeReview(np.column_stack((t, xy)), self.w)
        self.assertEqual(dialog.name.text(), "圆形")
        self.assertIn("半径", dialog.reason.text())
        self.assertIn("2 段", dialog.command.text())
        np.testing.assert_array_equal(dialog.preview.data, xy)
        np.testing.assert_array_equal(dialog.selection().points, xy)
        dialog.deleteLater()

    def test_manual_capture_is_independent_of_freeze_and_display_mode(self):
        w = self.w
        self.calibrate()
        w.shape_mark.click()
        w.feed(self.rows[400:620])
        w.estimator.button(0).click()
        w.freeze.click()
        frozen = w.path.data.copy()
        w.feed(self.rows[620:1300])
        w.update_ui()
        np.testing.assert_array_equal(w.path.data, frozen)
        self.assertTrue(w.shapes.drawing)
        self.assertIsNone(w.shapes.completed)
        w.shape_mark.click()
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        self.assertEqual(w.shape_name.text(), "圆形")
        self.assertEqual(len(w.drawing.queue), 1)
        np.testing.assert_array_equal(w.path.data, frozen)
        w.view_round.click()
        np.testing.assert_array_equal(w.path.data[:, 1:], w.shapes.completed.points)
        w.view_round.click()
        np.testing.assert_array_equal(w.path.data, frozen)
        w.freeze.click()
        w.estimator.button(2).click()
        w.update_ui()
        self.assertIn("圆形", w.shape_name.text())

        # A plain Plane never sees the recognition code or the UI controls.
        reference = Plane(w.base, w.cfg)
        reference.last = w.cal_rows[-1][0]
        points = [reference.step(row) for row in self.rows[len(w.cal_rows) : 1300]]

        def motion(items):
            return [(p.pen_x, p.pen_y, p.pen_vx, p.pen_vy) for p in items]

        np.testing.assert_array_equal(motion(w.history), motion(points))
        self.assertEqual(w.engine.pen.distance, reference.pen.distance)

    def test_space_is_scoped_to_the_drawing_page_and_manual_stop_only_zeros_speed(self):
        w = self.w
        self.calibrate()
        w.activateWindow()
        self.app.processEvents()
        QTest.keyClick(w, Qt.Key_Space)
        self.assertTrue(w.shapes.drawing)
        w.feed(self.rows[400:1300])
        w.update_ui()
        self.assertTrue(w.history[-1].still)
        QTest.keyClick(w, Qt.Key_S)
        self.assertTrue(w.shapes.drawing)
        self.assertIsNone(w.shapes.completed)
        self.assertFalse(w.drawing.queue)
        for tab in (0, 1):
            w.show_tools(tab)
            self.app.processEvents()
            QTest.keyClick(w.imu_tools, Qt.Key_Space)
            self.assertTrue(w.shapes.drawing)
        w.imu_tools.hide()
        w.activateWindow()
        self.app.processEvents()
        QTest.keyClick(w, Qt.Key_Space)
        w.update_ui()
        self.assertFalse(w.shapes.drawing)
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        self.assertEqual(len(w.drawing.queue), 1)

    def test_reset_and_interruption_cannot_join_unrelated_strokes(self):
        w = self.w
        for action in (w.zero_position, w.request_calibration, lambda: w.interrupt("测试断流")):
            with self.subTest(action=action):
                self.calibrate()
                w.shape_mark.click()
                w.feed(self.rows[400:740])
                self.assertTrue(w.shapes.drawing)
                action()
                w.update_ui()
                self.assertFalse(w.shapes.drawing)
                self.assertIsNone(w.shapes.completed)
                self.assertFalse(w.shape_review.isEnabled())
                self.assertFalse(w.shape_preview.isVisible())
                w.feed(self.rows[740:1300])
                self.assertFalse(w.drawing.queue)

    def test_empty_round_after_zero_can_restart_without_waiting_for_samples(self):
        w = self.w
        self.calibrate()
        w.zero.click()
        self.assertFalse(w.history)
        w.shape_mark.click()
        self.assertTrue(w.shapes.drawing)
        w.shape_mark.click()
        self.assertFalse(w.shapes.drawing)
        self.assertFalse(w.shape_review.isEnabled())
        self.assertFalse(w.drawing.queue)
        w.shape_mark.click()
        w.feed(self.rows[400:900])
        w.shape_mark.click()
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        self.assertEqual(len(w.drawing.queue), 1)

    def test_live_disconnect_cannot_report_unfinished_round(self):
        w = self.w
        self.calibrate()
        w.shape_mark.click()
        w.feed(self.rows[400:900])
        w.finish_source("IMU 已断开")
        self.assertFalse(w.shapes.drawing)
        self.assertFalse(w.drawing.queue)
        self.assertFalse(w.shape_mark.isEnabled())
        self.calibrate()
        self.assertIsNone(w.shapes.completed)

    def test_demo_waits_for_each_start_and_never_autocompletes_or_queues(self):
        w = self.w
        w.demo.click()
        w.opened -= 10
        w.tick()
        w.tick()
        self.assertTrue(w.shape_mark.isEnabled())
        self.assertFalse(w.shapes.drawing)
        self.assertIsNone(w.shapes.completed)
        self.assertLess(w.engine.pen.distance, 20)
        for _ in range(2):
            w.shape_mark.click()
            w.opened -= 4
            w.tick()
            self.assertTrue(w.shapes.drawing)
            self.assertIsNone(w.shapes.completed)
            w.shape_mark.click()
            self.assertEqual(w.shapes.completed.result.kind, "circle")
            self.assertFalse(w.drawing.queue)
        self.assertGreater(w.engine.pen.distance, 600)

    def test_replay_at_end_waits_for_explicit_stop_and_never_queues(self):
        w = self.w
        w.start_replay(self.rows[:900], "csv", "模拟记录")
        w.opened -= 4
        w.tick()
        w.shape_mark.click()
        w.opened -= 10
        w.tick()
        self.assertTrue(w.shapes.drawing)
        self.assertIsNone(w.shapes.completed)
        self.assertTrue(w.shape_mark.isEnabled())
        w.shape_mark.click()
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        self.assertFalse(w.drawing.queue)

    def test_round_and_live_odometry_match_during_a_three_second_circle(self):
        w = self.w
        rest = np.zeros((401, 7))
        rest[:, 0], rest[:, 3] = np.arange(401) / 100, 1.0
        w.reset_source("csv", "模拟圆")
        w.feed(rest)
        w.update_ui()
        w.shape_mark.click()
        t = np.arange(0.01, 5, 0.01)
        xy, _ = reference("circle", (t - 0.5) / 3)
        accel = np.gradient(np.gradient(xy, 0.01, axis=0), 0.01, axis=0) / G
        rows = np.column_stack((4 + t, accel, np.ones(len(t)), np.zeros((len(t), 3))))
        for batch in np.array_split(rows, 8):
            previous = w.round_path.data.copy()
            w.feed(batch)
            w.update_ui()
            np.testing.assert_array_equal(w.round_path.data[:len(previous)], previous)
            np.testing.assert_allclose(w.live_path.data[:, 1:3], w.round_path.data[:, 1:3])
        trace = w.round_path.data.copy()
        self.assertEqual(recognize(trace[:, 1:]).kind, "circle")
        np.testing.assert_allclose(np.ptp(trace[:, 1:], axis=0), [160, 160], atol=8)
        self.assertLess(np.linalg.norm(trace[-1, 1:]), 20)
        w.shape_mark.click()
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        np.testing.assert_array_equal(w.round_path.data, trace)
        np.testing.assert_array_equal(w.shape_preview.data, trace[:, 1:])
        self.assertFalse(w.drawing.queue)

    def test_incomplete_circle_from_six_axes_can_be_reviewed_without_sending(self):
        w = self.w
        rest = np.zeros((401, 7))
        rest[:, 0], rest[:, 3] = np.arange(401) / 100, 1.0
        w.reset_source("csv", "缺口圆")
        w.feed(rest)
        w.update_ui()
        w.shape_mark.click()
        t = np.arange(0.01, 4.5, 0.01)
        u = np.clip((t - 0.5) / 2, 0, 1)
        angle = np.deg2rad(320) * u**3 * (10 - 15 * u + 6 * u**2)
        xy = 80 * np.column_stack((np.sin(angle), 1 - np.cos(angle)))
        accel = np.gradient(np.gradient(xy, 0.01, axis=0), 0.01, axis=0) / G
        w.feed(np.column_stack((4 + t, accel, np.ones(len(t)), np.zeros((len(t), 3)))))
        w.update_ui()
        raw = w.round_path.data.copy()
        w.shape_mark.click()
        self.assertTrue(w.shape_review.isEnabled())
        self.assertIsNone(w.drawing.preview_packet)

        def accept_prediction(dialog):
            self.assertTrue(dialog.predict.isChecked())
            self.assertEqual(dialog.tail.kind, "圆弧")
            self.assertEqual(dialog.confirm_button.text(), "确认预览")
            self.assertTrue(dialog.confirm_button.isEnabled())
            dialog.confirm_button.click()
            return dialog.result()

        with patch.object(ShapeReview, "exec", accept_prediction):
            w.shape_review.click()
        self.assertEqual(w.reviewed.result.kind, "circle")
        self.assertAlmostEqual(w.reviewed.result.size_a_mm, 80, delta=4)
        self.assertTrue(w.reviewed.predicted_points)
        self.assertEqual([s[0] for s in w.drawing.preview_packet.path.segments], [2, 5])
        self.assertFalse(w.drawing.queue)
        np.testing.assert_array_equal(w.round_path.data, raw)
        np.testing.assert_array_equal(w.shape_preview.data, raw[:, 1:])
        np.testing.assert_array_equal(w.shapes.completed.points, raw[:, 1:])

    def test_pen_up_does_not_rewrite_or_refit_the_displayed_stroke(self):
        # An open arc has distinct real-time and stop-corrected estimates.
        # Feed the six-axis samples through the production estimator, then
        # stop after its last paint, with no new frame to trigger a redraw.
        w = self.w
        rest = np.zeros((401, 7))
        rest[:, 0], rest[:, 3] = np.arange(401) / 100, 1.0
        w.reset_source("csv", "模拟圆弧")
        w.feed(rest)
        w.update_ui()
        w.scale.setCurrentIndex(w.scale.findData(250))
        w.shape_mark.click()
        t = np.arange(0.01, 9, 0.01)
        xy, _ = reference("arc", (t - 0.5) / 6)
        accel = np.gradient(np.gradient(xy, 0.01, axis=0), 0.01, axis=0) / G
        w.feed(np.column_stack((4 + t, accel, np.ones(len(t)), np.zeros((len(t), 3)))))
        w.update_ui()
        self.app.processEvents()
        canvas = w.path
        drawn = canvas.data.copy()
        before = canvas.grab().toImage()
        thumbnail = w.shape_preview.grab().toImage()
        coords = [v.text() for v in w.coords]
        self.assertFalse(w.redraw)
        w.shape_mark.click()
        self.app.processEvents()
        stroke = w.shapes.completed
        self.assertTrue(stroke.corrected)
        self.assertIn("本轮轨迹", w.position_title.text())
        self.assertTrue(w.shape_review.isEnabled())
        pen = np.asarray([(p.pen_x, p.pen_y) for p in w.shapes.samples])
        expected = pen - pen[0]
        analysis = np.asarray(stroke.corrected_points)
        # The two estimates must be distinguishable, without requiring a large drift.
        self.assertFalse(np.allclose(expected, analysis - analysis[0], atol=0.0005))
        self.assertEqual(stroke.result, recognize(analysis))
        self.assertIs(w.path, canvas)
        np.testing.assert_array_equal(w.path.data, drawn)
        np.testing.assert_array_equal(w.path.data[:, 1:], expected)
        np.testing.assert_array_equal(w.path.data[:, 0], np.asarray(stroke.times) - stroke.start)
        self.assertEqual([v.text() for v in w.coords], coords)
        self.assertEqual(w.path.grab().toImage(), before)
        self.assertEqual(w.shape_preview.grab().toImage(), thumbnail)
        self.assertFalse(w.path.data.flags.writeable)
        self.assertEqual(w.path.range_mm, 250)
        self.assertEqual(w.live_path.range_mm, 250)
        w.history = deque(w.history, maxlen=12)

        def inspect(dialog):
            self.assertIs(dialog.rows, w.path.data)
            self.assertTrue(np.shares_memory(w.shape_preview.data, dialog.preview.data))
            np.testing.assert_array_equal(dialog.preview.data, w.shape_preview.data)
            dialog.set_range(1000, 3000)
            later = rest[:40].copy()
            later[:, 0] += w.last + 0.01
            w.feed(later)
            w.update_ui()
            self.assertEqual(len(w.live_path.data), 12)
            np.testing.assert_array_equal(w.path.data[:, 1:], expected)
            np.testing.assert_array_equal(dialog.preview.context, expected)
            np.testing.assert_array_equal(dialog.preview.data, expected[100:301])
            np.testing.assert_array_equal(dialog.selection().corrected_points, analysis[100:301])
            self.assertEqual(dialog.recognition, recognize(analysis[100:301]))
            dialog.reset_range()
            np.testing.assert_array_equal(dialog.preview.data, expected)
            return dialog.result()

        with patch.object(ShapeReview, "exec", inspect):
            w.review_shapes()
        np.testing.assert_allclose([float(v.text()) for v in w.coords],
                                   expected[-1] - expected[0], atol=0.0051)
        self.assertFalse(w.drawing.queue)
        w.shape_mark.click()
        self.assertIs(w.path, w.round_path)
        np.testing.assert_array_equal(w.path.data, [[0, 0, 0]])

    def test_separate_rounds_keep_the_same_pen_layer_under_the_standard_outline(self):
        self.calibrate("csv")
        w = self.w
        # Move well away from the original calibration point before drawing.
        w.feed(self.rows[400:900])
        w.update_ui()
        self.assertGreater(w.engine.pen.distance, 300)
        self.assertFalse(len(w.path.data))
        self.assertFalse(len(w.shape_preview.data))
        for size in ((1340, 836), (1080, 660)):
            w.resize(*size)
            w.shape_mark.click()
            self.assertIs(w.path, w.round_path)
            np.testing.assert_array_equal(w.path.data, [[0, 0, 0]])
            anchor = w.history[-1]
            self.assertGreater(np.hypot(anchor.pen_x, anchor.pen_y), 1)
            rows = self.rows[500:900].copy()
            rows[:, 0] += w.last + 0.01 - rows[0, 0]
            w.history = deque(w.history, maxlen=25)
            for chunk in np.array_split(rows, 8):
                old = w.path.data.copy()
                w.feed(chunk)
                w.update_ui()
                np.testing.assert_array_equal(w.path.data[:len(old)], old)
            self.app.processEvents()
            before = w.path.data.copy()
            image = w.path.grab().toImage()
            self.assertEqual(len(before), 401)
            self.assertEqual(len(w.live_path.data), 25)
            self.assertEqual(w.path.range_mm, 0)
            endpoint = w.history[-1]
            np.testing.assert_array_equal(before[-1, 1:], [
                endpoint.pen_x - anchor.pen_x, endpoint.pen_y - anchor.pen_y,
            ])
            w.shape_mark.click()
            self.app.processEvents()
            self.assertEqual(w.shapes.result.kind, "circle")
            np.testing.assert_array_equal(w.path.data, before)
            np.testing.assert_array_equal(w.shape_preview.data, before[:, 1:])
            self.assertIsNotNone(w.path.outline)
            self.assertIs(w.shape_preview.outline, w.path.outline)
            self.assertAlmostEqual(w.path.outline.radius_mm, w.shapes.result.size_a_mm)
            overlay = w.path.grab().toImage()
            self.assertNotEqual(overlay, image)
            # Removing just the overlay must reveal exactly the pen-down pixels.
            w.path.outline = None
            self.assertEqual(w.path.grab().toImage(), image)
            w.path.outline = w.shapes.completed.outline
            # Another complete circle between the buttons must not be drawn.
            rows[:, 0] += 4
            w.feed(rows)
            w.update_ui()
            self.app.processEvents()
            np.testing.assert_array_equal(w.path.data, before)
            self.assertEqual(w.path.grab().toImage(), overlay)
            self.assertFalse(w.drawing.queue)

    def test_long_stroke_thumbnail_and_review_share_every_captured_sample(self):
        self.calibrate()
        w = self.w
        corners = [(0, 0), (90, 0), (90, 90), (0, 90), (0, 0), (-80, 20)]
        points = np.vstack([np.linspace(a, b, 1201, endpoint=False)
                            for a, b in zip(corners, corners[1:])] + [corners[-1]])
        stroke = self.capture(points)
        self.assertTrue(w.shape_review.isEnabled())
        w.feed(self.rows[400:620])
        w.estimator.button(0).click()
        w.zero_canvas()
        np.testing.assert_array_equal(w.shape_preview.data, stroke.points)

        def inspect(dialog):
            self.assertIs(dialog.recognition, stroke.result)
            np.testing.assert_array_equal(dialog.preview.data, w.shape_preview.data)
            np.testing.assert_array_equal(w.path.data[:, 1:], dialog.preview.data)
            self.assertGreater(len(w.path.data), 4800)
            dialog.set_range(0, 48040)
            self.assertEqual(dialog.recognition.kind, "rectangle")
            np.testing.assert_array_equal(dialog.preview.context, w.shape_preview.data)
            np.testing.assert_array_equal(dialog.preview.data, w.shape_preview.data[:4805])
            dialog.reset_range()
            np.testing.assert_array_equal(dialog.preview.data, w.shape_preview.data)
            return dialog.result()

        with patch.object(ShapeReview, "exec", inspect):
            w.review_shapes()
        self.assertFalse(w.drawing.queue)

    def test_failed_round_review_uses_only_its_snapshot_and_needs_confirmation(self):
        w = self.w
        points = self.failed_round()
        w.feed(self.rows[400:900])  # A later valid circle must stay out of review.
        w.update_ui()
        history = [(p.pen_x, p.pen_y) for p in w.history]

        def choose(dialog):
            xy = dialog.rows[:, 1:]
            np.testing.assert_allclose(xy - xy[0], points, atol=1e-8)
            self.assertFalse(dialog.confirm_button.isEnabled())
            dialog.set_range(int(dialog.times[0]), int(dialog.times[-2]))
            self.assertEqual(dialog.name.text(), "矩形")
            self.assertTrue(dialog.confirm_button.isEnabled())
            self.assertFalse(w.drawing.queue)

        def cancel(dialog):
            choose(dialog)
            dialog.reject()
            return dialog.result()

        def confirm(dialog):
            choose(dialog)
            dialog.confirm_button.click()
            return dialog.result()

        with patch.object(ShapeReview, "exec", cancel):
            w.shape_review.click()
        self.assertFalse(w.drawing.queue)
        self.assertTrue(w.shape_review.isEnabled())
        with patch.object(ShapeReview, "exec", confirm):
            w.shape_review.click()
        w.update_ui()
        self.assertEqual(w.reviewed.result.kind, "rectangle")
        np.testing.assert_array_equal(w.shape_preview.data, w.shapes.completed.points[:-1])
        np.testing.assert_array_equal(w.shape_preview.context, w.shapes.completed.points)
        np.testing.assert_array_equal(w.path.context, w.shape_preview.context)
        np.testing.assert_array_equal(w.path.data[:, 1:], w.shape_preview.data)
        self.assertTrue(np.shares_memory(w.path.context, w.path.data))
        self.assertFalse(w.shape_review.isEnabled())
        w.shape_review.click()
        self.assertEqual(len(w.drawing.queue), 1)
        self.assertEqual(w.drawing.queue[0].packet.kind, "rectangle")
        self.assertIs(w.path.outline, w.reviewed.outline)
        self.assertIs(w.path.outline, w.shape_preview.outline)
        np.testing.assert_allclose(w.path.outline.centroid_mm, (50, 50))
        np.testing.assert_allclose(w.path.outline.vertices_mm,
                                   [(0, 0), (100, 0), (100, 100), (0, 100)], atol=1e-8)
        self.assertEqual([(p.pen_x, p.pen_y) for p in w.history], history)
        w.shape_mark.click()
        self.assertIsNone(w.shape_preview.context)
        self.assertIsNone(w.shape_preview.outline)
        self.assertIsNone(w.path.outline)

    def test_whole_and_selected_triangle_share_the_overlay_and_queue_coordinates(self):
        self.calibrate()
        w = self.w
        points = np.array([(0, 0), (60, 0), (20, 40), (0, 0)])
        direct = self.capture(points)
        first = w.drawing.queue[0]
        self.assertIs(direct.outline, w.round_path.outline)
        np.testing.assert_allclose(direct.outline.centroid_mm, [80 / 3, 40 / 3])
        np.testing.assert_allclose(direct.outline.vertices_mm, points[:-1], atol=1e-8)
        np.testing.assert_allclose(
            [seg[1:] for seg in first.path.segments],
            [(73.33, 86.67), (133.33, 86.67), (93.33, 126.67), (73.33, 86.67)], atol=1e-5,
        )
        self.assertIn("73.33, 86.67", w.drawing.queue_list.item(0).toolTip())

        # Neither a different origin nor extra samples outside the selection
        # may change the final job. The displayed center must move with the ink.
        shifted = points + [38, -42]
        self.capture(np.vstack(([0, 0], shifted, [210, 90])))
        self.assertIsNone(w.path.outline)
        self.assertEqual(len(w.drawing.queue), 1)

        def choose(dialog):
            dialog.set_range(10, 40)
            self.assertEqual(dialog.preview.outline, dialog.selection().outline)
            np.testing.assert_allclose(dialog.preview.outline.centroid_mm,
                                       [38 + 80 / 3, -42 + 40 / 3])
            self.assertEqual(len(w.drawing.queue), 1)
            dialog.confirm_button.click()
            return dialog.result()

        with patch.object(ShapeReview, "exec", choose):
            w.shape_review.click()
        self.assertEqual(len(w.drawing.queue), 2)
        self.assertEqual(w.drawing.queue[1].path.payload(), first.path.payload())
        self.assertIs(w.path.outline, w.shape_preview.outline)
        np.testing.assert_allclose(w.path.outline.vertices_mm, shifted[:-1], atol=1e-8)
        np.testing.assert_array_equal(w.path.data[:, 1:], shifted)

    def test_prediction_is_an_overlay_until_explicit_review_confirmation(self):
        self.calibrate()
        w = self.w
        points = [(0, 0), (100, 0), (100, 100), (0, 100), (0, 40)]
        captured = self.capture(points)
        self.assertIsNone(captured.predicted_points)
        self.assertEqual(captured.result.kind, "unknown")

        def preview(dialog):
            self.assertTrue(dialog.predict.isChecked())
            self.assertEqual(dialog.recognition.kind, "rectangle")
            self.assertTrue(dialog.confirm_button.isEnabled())
            self.assertFalse(w.drawing.queue)
            return 0

        with patch.object(ShapeReview, "exec", preview):
            w.shape_review.click()
        self.assertFalse(w.drawing.queue)
        self.assertIsNone(w.round_path.prediction)
        self.assertIsNone(w.reviewed)

        def confirm(dialog):
            preview(dialog)
            dialog.confirm_button.click()
            return dialog.result()

        with patch.object(ShapeReview, "exec", confirm):
            w.shape_review.click()
        self.assertEqual(len(w.drawing.queue), 1)
        self.assertEqual(w.drawing.queue[0].source, "预测复核")
        self.assertEqual(w.drawing.queue[0].path.segments, (
            (2, 50, 50), (4, 150, 50), (4, 150, 150), (4, 50, 150), (4, 50, 50),
        ))
        self.assertIs(w.reviewed.outline, w.path.outline)
        self.assertIs(w.path.outline, w.shape_preview.outline)
        self.assertFalse(w.shape_review.isEnabled())
        np.testing.assert_array_equal(w.path.data[:, 1:], points)
        np.testing.assert_array_equal(w.shape_preview.data, points)
        self.assertEqual(w.path.prediction, w.reviewed.predicted_points)
        self.assertEqual(w.shape_preview.prediction, w.path.prediction)
        self.assertIn("预测", w.shape_detail.text())
        self.assertAlmostEqual(float(w.coords[1].text()), 40)
        self.assertIsNone(w.shapes.completed.predicted_points)
        w.shape_mark.click()
        self.assertIsNone(w.round_path.prediction)
        self.assertIsNone(w.shape_preview.prediction)

    def test_both_forecasts_survive_confirmation_only_as_separate_overlays(self):
        self.calibrate()
        w = self.w
        # Missing 26 mm before the selected start and 25 mm after the end.
        points = [(0, 0), (74, 0), (74, 100), (-26, 100), (-26, 25)]
        capture = self.capture(points)
        self.assertFalse(w.drawing.queue)
        self.assertFalse(capture.has_prediction)

        def confirm(dialog):
            self.assertTrue(dialog.predict.isChecked())
            self.assertEqual(dialog.recognition.kind, "rectangle")
            self.assertTrue(dialog.confirm_button.isEnabled())
            self.assertFalse(w.drawing.queue)
            dialog.confirm_button.click()
            return dialog.result()

        with patch.object(ShapeReview, "exec", confirm):
            w.shape_review.click()
        self.assertEqual(len(w.drawing.queue), 1)
        self.assertEqual(w.drawing.queue[0].source, "预测复核")
        self.assertEqual(w.drawing.queue[0].path.segments, (
            (2, 50, 50), (4, 150, 50), (4, 150, 150), (4, 50, 150), (4, 50, 50),
        ))
        self.assertIs(w.reviewed.outline, w.path.outline)
        self.assertIs(w.path.outline, w.shape_preview.outline)
        self.assertIs(w.path.start_prediction, w.reviewed.predicted_start_points)
        self.assertIs(w.path.prediction, w.reviewed.predicted_points)
        for view in (w.path, w.shape_preview):
            np.testing.assert_allclose(view.start_prediction[-1], [-26, 0], atol=1e-8)
            np.testing.assert_allclose(view.prediction[-1], [-26, 0], atol=1e-8)
        np.testing.assert_array_equal(w.path.data[:, 1:], points)
        np.testing.assert_array_equal(w.shape_preview.data, points)
        self.assertFalse(capture.has_prediction)
        w.shape_mark.click()
        for view in (w.path, w.shape_preview):
            self.assertIsNone(view.start_prediction)
            self.assertIsNone(view.prediction)

    def test_interruption_while_review_dialog_is_open_invalidates_selection(self):
        w = self.w
        self.failed_round()

        def confirm_after_gap(dialog):
            dialog.set_range(int(dialog.times[0]), int(dialog.times[-2]))
            self.assertEqual(dialog.name.text(), "矩形")
            w.interrupt("模拟断流")
            dialog.confirm_button.click()
            return dialog.result()

        with patch.object(ShapeReview, "exec", confirm_after_gap):
            w.shape_review.click()
        self.assertFalse(w.drawing.queue)
        self.assertIsNone(w.reviewed)

    def test_review_of_replay_only_previews_valid_segment(self):
        w = self.w
        self.calibrate("csv")
        self.capture([(0, 0), (100, 0), (100, 100), (0, 100), (0, 0), (-100, 20)])
        w.finish_source("回放完成")

        def preview(dialog):
            dialog.set_range(int(dialog.times[0]), int(dialog.times[-2]))
            self.assertEqual(dialog.confirm_button.text(), "确认预览")
            dialog.confirm_button.click()
            return dialog.result()

        with patch.object(ShapeReview, "exec", preview):
            w.shape_review.click()
        self.assertEqual(w.reviewed.result.kind, "rectangle")
        self.assertFalse(w.drawing.queue)
        self.assertFalse(w.shape_review.isEnabled())
        self.assertEqual([s[0] for s in w.drawing.preview_packet.path.segments], [2] + [4] * 4)

    def test_start_discards_failed_round_and_does_not_merge_the_next_circle(self):
        w = self.w
        self.failed_round()
        w.shape_mark.click()
        self.assertIsNone(w.shapes.completed)
        self.assertFalse(w.shape_review.isEnabled())
        w.feed(self.rows[400:1000])
        self.assertFalse(w.drawing.queue)
        w.shape_mark.click()
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        self.assertFalse(w.shape_review.isEnabled())
        self.assertEqual(len(w.drawing.queue), 1)
        w.zero.click()
        self.assertEqual(len(w.drawing.queue), 1)

    def test_rectangle_keeps_both_dimensions_in_compact_detail(self):
        self.calibrate()
        self.capture([(0, 0), (90, 0), (90, 50), (0, 50), (0, 0)])
        self.assertIn("90.00 × 50.00 mm", self.w.shape_detail.text())
        self.assertEqual(self.w.drawing.queue[0].packet.kind, "rectangle")

    def test_partial_correction_never_replaces_selected_raw_coordinates(self):
        self.calibrate()
        points = [(0, 0), (100, 0), (100, 100), (0, 100), (0, 0)]
        times = [0.25, 0.25, 0.50, 0.75, 0.75]
        raw = [(i / 100, 2 * i, 0) for i in range(101)]
        corrected = [(t, x, y) for t, (x, y) in zip(times, points)]
        dialog = ShapeReview(raw, self.w, corrected=corrected)
        dialog.set_range(250, 750)
        self.assertEqual(dialog.name.text(), "未识别")
        self.assertIn("原始笔迹", dialog.reason.text())
        self.assertFalse(dialog.selection().corrected)
        np.testing.assert_array_equal(dialog.preview.data, np.asarray(raw)[25:76, 1:])
        np.testing.assert_array_equal(dialog.preview.context, np.asarray(raw)[:, 1:])
        dialog.reset_range()
        self.assertFalse(dialog.selection().corrected)
        self.assertIn("原始笔迹", dialog.reason.text())
        np.testing.assert_array_equal(dialog.preview.data, np.asarray(raw)[:, 1:])
        dialog.deleteLater()

    def test_marking_during_recording_does_not_split_the_saved_capture(self):
        w = self.w
        self.calibrate("csv")
        w.record.click()
        folder = w.recorder.folder
        w.shape_mark.click()
        self.assertTrue(w.shapes.drawing)
        w.feed(self.rows[400:1200])
        w.shape_mark.click()
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        w.feed(self.rows[1200:1300])
        self.assertEqual(w.recorder.count, 900)
        w.record.click()
        self.assertEqual(len(xy_data.read_rows(folder / "六轴.csv")), 900)
