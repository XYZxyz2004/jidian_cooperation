"""Check display origins against the continuous IMU trajectory, without hardware."""

import csv
import os
import tempfile
import unittest
from collections import deque
from pathlib import Path
from unittest.mock import patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication

from host_app.ink.xy_data import demo
from host_app.ui.fusion_window import FusionWindow


class CanvasOriginTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        cls.rows = demo(circle=True)

    def setUp(self):
        self.enterContext(patch("serial.tools.list_ports.comports", return_value=[]))
        self.serial = self.enterContext(patch("serial.Serial"))
        output = self.enterContext(tempfile.TemporaryDirectory())
        self.w = FusionWindow(Path(output))
        self.addCleanup(self.w.close)
        self.w.timer.stop()
        self.w.reset_source("csv", "模拟记录")

    def tearDown(self):
        self.serial.assert_not_called()

    def feed(self, rows):
        self.w.feed(rows)
        self.w.update_ui()

    def assert_display(self, xy):
        w = self.w
        np.testing.assert_allclose(w.path.data[-1, 1:3], xy, atol=1e-8)
        np.testing.assert_allclose([float(v.text()) for v in w.coords], xy, atol=0.0051)
        w.channel.setCurrentIndex(2)  # Displacement
        w.update_ui()
        np.testing.assert_allclose(w.trace.data[-1, 1:3], xy, atol=1e-8)

    def draw_circle(self):
        self.feed(self.rows[:400])
        self.w.shape_mark.click()
        self.feed(self.rows[400:900])
        self.w.shape_mark.click()
        self.w.update_ui()
        self.assertEqual(self.w.shapes.completed.result.kind, "circle")

    def test_recenter_midstroke_keeps_motion_and_shifts_each_view(self):
        w = self.w
        self.feed(self.rows[:400])
        w.shape_mark.click()
        self.feed(self.rows[400:607])
        self.assertTrue(w.shapes.drawing)
        state = w.engine.snapshot()
        history = [(p.t, p.pen_x, p.pen_y) for p in w.history]
        stroke = list(w.shapes.points)
        origin = w.history[-1]
        w.canvas_zero.click()
        w.update_ui()
        self.assertEqual(w.engine.snapshot(), state)
        self.assertEqual([(p.t, p.pen_x, p.pen_y) for p in w.history], history)
        self.assertEqual(w.shapes.points, stroke)
        self.assertTrue(w.shapes.drawing)
        self.assertEqual(len(w.path.data), 1)
        self.assert_display([0, 0])

        self.feed(self.rows[607:617])
        point = w.history[-1]
        for index, prefix in enumerate(("rel_", "", "pen_")):
            with self.subTest(view=index):
                w.estimator.button(index).click()
                w.update_ui()
                xy = [
                    getattr(point, prefix + axis) - getattr(origin, prefix + axis)
                    for axis in ("x", "y")
                ]
                np.testing.assert_allclose(w.path.data[0, 1:3], [0, 0], atol=1e-8)
                self.assert_display(xy)
                w.channel.setCurrentIndex(0)  # Velocity stays in the original frame.
                w.update_ui()
                np.testing.assert_allclose(
                    w.trace.data[-1, 1:3],
                    [getattr(point, prefix + axis) for axis in ("vx", "vy")],
                )
        self.feed(self.rows[617:900])
        self.assertIsNone(w.shapes.completed)
        w.shape_mark.click()
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        # An explicit live view stays selected. Its zero never clips the pen trace.
        self.assertIs(w.path, w.live_path)
        w.view_round.click()
        self.assertIs(w.path, w.round_path)
        np.testing.assert_array_equal(w.path.data[:, 1:], w.shapes.completed.points)
        self.assertGreater(len(w.path.data), len(w.live_path.data))
        # The stop correction revises x/y in place, while live_x/y stay fixed.
        w.estimator.button(1).click()
        w.original.setChecked(True)
        w.update_ui()
        np.testing.assert_allclose(w.path.data[0, 1:5], 0, atol=1e-8)

    def test_recording_and_distance_keep_their_original_reference(self):
        w = self.w
        self.feed(self.rows[:590])
        w.record.click()
        folder = w.recorder.folder
        self.feed(self.rows[590:607])
        distance = w.kin["累计路程"].text()
        self.assertTrue(w.canvas_zero.isEnabled())
        self.assertFalse(w.calibrate.isEnabled())
        self.assertFalse(w.zero.isEnabled())
        w.canvas_zero.click()
        self.assertEqual(w.kin["累计路程"].text(), distance)
        self.assertEqual(w.kin["距原点"].text(), "0.00 mm")
        self.feed(self.rows[607:900])
        w.record.click()
        with (folder / "XY里程计.csv").open(encoding="utf8") as stream:
            recorded = [
                (float(r["pen_x_mm"]), float(r["pen_y_mm"]))
                for r in csv.DictReader(stream)
            ]
        expected = [(p.pen_x, p.pen_y) for p in list(w.history)[-310:]]
        np.testing.assert_allclose(recorded, expected)

    def test_start_during_freeze_uses_latest_live_position(self):
        w = self.w
        self.feed(self.rows[:607])
        w.freeze.click()
        self.assertFalse(w.canvas_zero.isEnabled())
        self.feed(self.rows[607:900])
        self.assertFalse(w.shapes.drawing)
        self.assertIsNone(w.shapes.completed)
        w.shape_mark.click()
        self.assertTrue(w.shapes.drawing)
        self.assertFalse(w.freeze.isChecked())
        self.assert_display([0, 0])
        self.assertEqual(len(w.path.data), 1)

    def test_same_timestamp_and_rolling_history_keep_the_correct_origin(self):
        w = self.w
        rows = self.rows.copy()
        rows[:, 0] = np.arange(len(rows)) // 3 * 0.03
        w.history = deque(maxlen=8)
        self.feed(rows[:607])
        origin = w.history[-1]
        w.canvas_zero.click()
        self.feed(rows[607:609])
        self.assertEqual(w.history[-1].t, origin.t)
        self.assertEqual(len(w.path.data), 3)
        self.feed(rows[609:625])
        p = w.history[-1]
        self.assertEqual(len(w.path.data), 8)
        self.assert_display([p.pen_x - origin.pen_x, p.pen_y - origin.pen_y])

    def test_canvas_zero_keeps_the_finished_stroke_and_preview(self):
        w = self.w
        self.draw_circle()
        result = w.shapes.completed
        command = w.drawing.command.text()
        w.canvas_zero.click()
        self.assert_display([0, 0])
        self.assertIs(w.shapes.completed, result)
        self.assertIs(w.path, w.live_path)
        w.view_round.click()
        np.testing.assert_array_equal(w.path.data[:, 1:], result.points)
        w.view_round.click()
        self.assert_display([0, 0])
        self.assertEqual(w.drawing.command.text(), command)
        self.assertTrue(w.shape_mark.isEnabled())
        self.assertFalse(w.drawing.queue)

    def test_start_sets_a_new_origin_and_recognizes_a_second_circle(self):
        w = self.w
        self.draw_circle()
        first = w.shapes.completed
        self.feed(self.rows[900:920])
        point = w.history[-1]
        self.assertGreater(np.hypot(point.pen_x, point.pen_y), 1)
        state, count = w.engine.snapshot(), len(w.history)
        w.shape_mark.click()
        w.update_ui()
        self.assertTrue(w.shapes.drawing)
        self.assertIsNone(w.shapes.completed)
        self.assertEqual(w.engine.snapshot(), state)
        self.assertEqual(len(w.history), count)
        self.assertEqual(len(w.path.data), 1)
        self.assert_display([0, 0])

        # Continue the same sampling clock through a second simulated stroke.
        second = self.rows[500:900].copy()
        second[:, 0] += 4.2
        self.feed(second)
        self.assertIsNone(w.shapes.completed)
        w.shape_mark.click()
        self.assertEqual(w.shapes.completed.result.kind, "circle")
        self.assertGreater(w.shapes.completed.start, first.end)
        self.assertGreater(w.engine.pen.distance, state["pen"]["distance"])
        self.assertIs(w.path, w.round_path)
        np.testing.assert_array_equal(w.path.data[:, 1:], w.shapes.completed.points)
        w.view_round.click()
        self.assertIs(w.path, w.live_path)
        last = w.history[-1]
        self.assert_display([last.pen_x - point.pen_x, last.pen_y - point.pen_y])

    def test_odometry_reset_and_new_calibration_discard_old_display_offsets(self):
        w = self.w
        for action in (w.zero, w.calibrate):
            with self.subTest(action=action.text()):
                w.reset_source("demo", "模拟输入")
                self.feed(self.rows[:900])
                w.canvas_zero.click()
                w.update_ui()
                self.assert_display([0, 0])
                base = w.base
                action.click()
                self.assertFalse(w.history)
                if action is w.zero:
                    self.assertIs(w.base, base)
                    self.assertEqual(w.engine.pen.distance, 0)
                else:
                    self.assertIsNone(w.engine)
                self.feed(self.rows[900:1300])
                if action is w.calibrate:
                    self.assertIsNot(w.base, base)
                p = w.history[-1]
                self.assertIs(w.path, w.round_path)
                self.assertFalse(len(w.path.data))
                w.view_round.click()
                self.assert_display([p.pen_x, p.pen_y])
